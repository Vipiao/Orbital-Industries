# Rendering Pins

Work deferred out of the shadow overhaul, kept here so the reasoning does not have to be
rediscovered. Each pin states what it is, why it was left, and what has to hold for it to be
correct — the last part matters most, because two of these are easy to implement wrongly in a
way that looks fine until it does not.

---

## Measured baseline

Replay of `recordings/003_lattice_benchmark`, 8076 frames, GPU timings.

Measured with per-cascade caster culling on and off, the two runs differing only in the
margin constant so nothing else moves between them.

| pass   | unculled | culled  | change |
|--------|----------|---------|--------|
| shadow | 1.70 ms  | 0.31 ms | −82%   |
| light  | 0.55 ms  | 0.53 ms | −3%    |
| frame  | 3.57 ms  | 2.08 ms | −42%   |
| wall   | 4.02 ms  | 2.49 ms | −38%   |

The shadow pass was ~48% of frame GPU time and is now ~15%.

### How to measure

Two clocks are unavailable here and both mislead if used anyway:

- **Wall clock is pinned by vsync.** `m_swapInterval` defaults to 1, so frame time reads as
  the refresh interval no matter what the GPU did. Benchmark runs set it to 0.
- **`TimeHandler::now()` replays recorded time points.** Under `Mode::PLAY` it returns what
  the recording stored, not what the clock says, so anything timed through it measures the
  session that was captured rather than the one being run.

So timing goes through `GL_TIMESTAMP` queries on the GPU timeline instead. Unlike
`GL_TIME_ELAPSED` those interleave, so an inner pass can be bracketed inside an outer one;
results are read a few frames late so the readback never stalls the pipeline. Discard the
opening ~120 frames — shader compiles, texture uploads and the CDLOD tree settling all land
there.

Run-to-run spread on identical binaries is about **0.2%**. Treat anything under ~0.5% as noise.

To A/B a culling change without touching anything else, set `k_casterBoundsMargin` in
`CdlodHandler.cpp` to a huge value: every patch then falls in tier 0, every cascade draws the
whole selection, and the build reproduces the unculled behaviour exactly.

---

## Pin 1 — Per-cascade caster culling — **DONE**

Implemented. `ShadowRenderer` exports one `Cylinder` per cascade in camera-relative world axes;
`CdlodHandler` carries those into each body's frame, stamps every selected patch with the
innermost volume it can cast into, and counting-sorts the selection so a cascade draws a prefix
of what the camera draws whole. The tier travels down on `FrameRenderParams::casterTier`, whose
default asks for everything, so the handlers that do not group their work needed no changes.

Typical selection: 2034 patches total, of which cascade 0 draws 11 and cascade 1 draws 103.

Two properties worth not losing:

- **Omission is correct without any nesting assumption.** A patch is skipped for cascade *c*
  only when it is in none of volumes 0…*c*, and so in particular not in *c*. Nesting affects
  only how much is drawn needlessly.
- **The volume is a cylinder, not the ortho box, and that is exact rather than conservative.**
  Under light this parallel a caster's perpendicular offset from the axis equals its shadow's,
  so a caster outside the inscribed radius can only shadow points the lighting pass never
  assigns to that cascade.

Still uncalled: `MeshHandler` and `InstanceHandler` draw everything into every cascade. Meshes
would need a bounds concept that may not exist yet; per-instance culling means rebuilding the
instance buffer per cascade and is not localized. Neither is worth touching until measurement
says they cost something.

## Pin 2 — Stable light basis and texel snapping

`updateCascades` rerolls the light basis every frame off `Hash::pcgUnit3(frameNum)`, turning the
texel lattice about the light axis so the staircase along a shadow edge lands somewhere new each
frame rather than standing still.

It does **not** affect what a cascade covers. The lighting pass takes each cascade out to the
sphere inscribed in its square cross-section, and no roll of a square moves its inscribed
circle, so the rim never enters the picture and the caster volumes are round for the same
reason. This is also why the roll costs nothing in culling: the buckets are roll-invariant, and
would stay valid even if the selection were ever cached across frames.

What the roll does cost is texel snapping — quantizing each cascade's centre to whole
shadow-map texels in light space, which is the only exact fix for shadow crawl rather than a
way of spreading it. Snapping needs a basis that holds still, so dropping the roll and adding
snapping are one change, not two. The trade is a stable lattice against a moving one: crawl
disappears, and whatever aliasing the roll was dithering stops being dithered.

Note the cascades are pushed along the view direction by `k_cascadePush`, so their centres move
when the camera turns. Snapping has to quantize the pushed centre.

## Pin 3 — `getLightSpaceMatricesForViewSpace` allocates per frame

Returns `std::vector<glm::dmat4>` by value, one heap allocation per frame. Removing it means
changing the return type, which ripples into `DeferredRenderer`'s public signature — more
interface churn than roughly 100 ns per frame justifies. Worth folding in only if that
signature is being changed for some other reason.

(The two allocations *inside* `endGeometryPassAndRenderLighting` were local to the function
body and are already gone.)

## Pin 4 — Fewer, larger leaf cards in the ash's L2

L0, L1 and L2 all carry the same 880 leaf cards (1760 triangles); only the branches thin out.
L2 is drawn from 50 to 100 m, where a single card covers a handful of pixels, and the trees
measure vertex-bound: trimming L2's cards to outlines made it 0.95 ms slower in recording 007,
not faster. Merging neighbouring cards into larger clump cards, with a baked clump texture,
should cut L2's vertex work several times over. L1 could follow if L2 holds up visually.

What has to hold: the silhouette and density at 50 m must still match L1 closely enough that
the dither between them does not show, and the clump texture must keep the alpha cutoff
behaviour of `leaves.png` so the shadow and pre-pass programs need no change. The Blender
source is `~/OneDrive/blender/55_ash_tree/tree.blend`.

## Pin 5 — Anchored shadow maps as an engine interface

Static casters (terrain, trees) are redrawn into the camera cascades every frame although they
never move. In recording 007 that is 0.66 ms of terrain plus 1.39 ms of trees.

Design:
- The camera cascades stay for dynamic objects (characters, vehicles), with the 4096 m one
  dropped.
- A new engine component owns **anchored shadow maps**: each has its own light matrix and map
  (about 1024 m across), bound to a frame from an SSBO the same way a planet's
  position/orientation/velocity/angular velocity is, so it rides with the body instead of the
  camera.
- The interface lets the caller create such a map and say which casters render into it, e.g.
  this scatter set and this CDLOD body only. The component decides itself when to redraw: when
  the sun has turned or the camera has moved far enough inside the covered area.
- `GraphicsEngine` stays a thin handler that forwards to the component. The lighting pass looks
  up the camera cascades and the anchored maps and takes the darker result.
- The game layer only sets it up: one anchored map for the planet, with the trees and the
  ground assigned to it.

What has to hold: Pin 2 first (a stable light basis and texel snapping), since a map that
rerolls its basis every frame cannot be cached. The redraw threshold for the sun's turn is
tuned by eye against the planet's spin.

## Pin 6 — Baking the far scene and redrawing it every few frames

Draw everything beyond about 1 km into a cached buffer and redraw that only every N frames,
with the near scene live every frame.

Why it was left: the saving looks small next to its complexity.
- Turning the camera invalidates a screen-space bake at once. A cube map around the camera
  survives turning but costs about six times the far content per refresh; a screen-space bake
  with a margin and depth reprojection is cheaper but shows gaps on fast turns.
- At 1 km on a 2560 px screen, 1 m of travel shifts the image about 1.5 px. Walking is fine,
  a ship at 100 m/s is not, and at altitude nearly everything is far. Refresh by distance
  moved, not by frame count.
- A refresh done in one frame is a spike; it has to be sliced (one cube face per frame).
- Terrain is continuous, so the 1 km boundary needs a soft blend like the impostor fade.

In recording 007 the far content is mostly the impostors from 1 to 2 km and the horizon
terrain; estimated under 1 ms. Measure the ceiling before building anything: stop drawing
terrain and impostors past 1 km and compare. A cheaper attack on the same cost is simpler
terrain shading past some distance, without the full per-pixel noise.
