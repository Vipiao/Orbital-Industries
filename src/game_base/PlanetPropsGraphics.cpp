// PlanetPropsGraphics.cpp
#include "PlanetPropsGraphics.h"
#include "src/world/PlanetSurface.h"
#include "src/world/PlanetSurfaceGlsl.h"
#include "graphics/GraphicsEngine.h"
#include "graphics/ShaderProgram.h"
#include <algorithm>
#include <cassert>
#include <functional>
#include <iostream>
#include <stdexcept>
#include <vector>

namespace {

// An ash from EZ-Tree, exported from Blender with the material names setConfig
// gives. Its L0.obj stands this tall on Z = 0.
const std::string k_treeDir{"../media/models/ash_tree/"};
constexpr double k_treeHeightMetres{27.7};

}  // namespace

std::weak_ptr<ScatterSet> PlanetPropsGraphics::createSet(GraphicsEngine* graphics,
                                                         const PropPatchGrid& grid,
                                                         const std::string& surfaceFigures) {
    // Figures written once, the snippet read again on every reload
    const std::string figures{
        surfaceFigures + propPatchGridGlsl(grid) + "const uint k_propCandidatesPerSide = " +
        std::to_string(k_candidatesPerSide) + "u;\n" +
        "const float k_propMinScale = " + glslFloat(k_propMinScale) + ";\n" +
        "const float k_propScaleSpan = " + glslFloat(k_propScaleSpan) + ";\n\n"};
    const std::weak_ptr<ScatterSet> set{graphics->createScatterSet(setConfig(grid), [figures] {
        return figures + ShaderProgram::loadTextFileFromPath("../src/world/planet_props.glsl");
    })};

    // Beside the binary, for looking at by eye
    if (!graphics->writeScatterImpostorImages(set, ".")) {
        std::cerr << "Could not write the props' impostor images\n";
    }
    return set;
}

ScatterSetConfig PlanetPropsGraphics::setConfig(const PropPatchGrid& grid) {
    ScatterMaterial bark{};
    bark.m_name = "branches.001";
    bark.m_colorTexturePath = k_treeDir + "albedo.png";
    bark.m_normalTexturePath = k_treeDir + "normal.png";
    ScatterMaterial leaves{};
    leaves.m_name = "leaves.001";
    leaves.m_colorTexturePath = k_treeDir + "leaves.png";

    ScatterKind tree{};
    // Each dithers into the next over the last tenth of its distance
    tree.m_lods = {ScatterLod{k_treeDir + "L0.obj", 25.0, 2.5},
                   ScatterLod{k_treeDir + "L1.obj", 50.0, 5.0},
                   ScatterLod{k_treeDir + "L2.obj", 100.0, 10.0}};
    tree.m_materials = {bark, leaves};

    // Over the last 300 m trees shrink and sink into the ground by their height,
    // so the forest thins out instead of ending in a line
    ScatterImpostor impostor{};
    impostor.m_maxDistance = 2000.0;
    impostor.m_fadeBandMetres = 300.0;
    impostor.m_fadeOffsetMetres = glm::dvec3{0.0, 0.0, -k_treeHeightMetres};
    // Farther out a tree is too small to show the snap between views
    impostor.m_blendViewsMetres = 400.0;
    // Views about 6 degrees apart; 192 px pictures in 224 = 7 * 32 px cells, clean
    // down to mip 5
    impostor.m_bake.m_viewsPerSide = 16;
    impostor.m_bake.m_viewPixels = 224;
    impostor.m_bake.m_borderPixels = 16;
    tree.m_impostor = impostor;
    // Few branches and 256 leaf cards cut to the outline of their leaves: in a fine
    // shadow map leaf cards cost by area.
    // Short, as a low sun over a wooded ridge cost ~25 ms at 2 km.
    tree.m_shadow = ScatterShadow{k_treeDir + "LS_trim.obj", 100.0, 20.0};

    ScatterSetConfig config{};
    config.m_kinds = {tree};
    config.m_maxPatches = grid.maxPatchesWithin(keepReach(config.drawDistance()));
    config.m_itemsPerPatch = k_candidatesPerSide * k_candidatesPerSide;
    // The near two, out to 64 m
    config.m_shadowCascades = 2;
    return config;
}

double PlanetPropsGraphics::keepReach(double rangeMetres) {
    return rangeMetres + k_searchStepMetres + k_rangeMarginMetres;
}

PlanetPropsGraphics::PlanetPropsGraphics(GraphicsEngine* graphics,
                                         std::weak_ptr<ScatterSet> set,
                                         const PropPatchGrid& grid,
                                         std::shared_ptr<const PlanetSurface> surface,
                                         int ssboIndex)
    : m_graphics{graphics}, m_grid{grid}, m_surface{std::move(surface)},
      m_rangeMetres{setConfig(grid).drawDistance()},
      m_maxPatches{setConfig(grid).m_maxPatches} {
    if (!m_graphics || !m_surface) {
        throw std::runtime_error{"PlanetPropsGraphics: graphics and surface must be non-null"};
    }
    m_instance = m_graphics->createScatterInstance(set, ssboIndex);
}

PlanetPropsGraphics::~PlanetPropsGraphics() {
    m_graphics->removeScatterInstance(m_instance);
}

void PlanetPropsGraphics::updateView(const glm::dvec3& cameraLocal) {
    assert(glm::length(cameraLocal) > 0.0 && "the camera is at the planet's centre");
    const double heightAboveGround{
        glm::length(cameraLocal) - glm::length(m_surface->surfacePoint(cameraLocal))};
    const glm::dvec3 direction{glm::normalize(cameraLocal)};

    if (heightAboveGround > keepReach(m_rangeMetres)) {
        removeAll();
        return;
    }

    const bool addable{heightAboveGround <= m_rangeMetres};
    const bool moved{!m_searchDirection ||
                     m_surface->getRadius() * glm::length(direction - *m_searchDirection) >=
                         k_searchStepMetres};
    if (moved || addable != m_searchAddable) {
        search(direction, addable);
    }
    addPending();
}

// Distances run along the sphere and leave out the camera's height, so they err
// on keeping a patch too long, never too short.
void PlanetPropsGraphics::search(const glm::dvec3& direction, bool addable) {
    m_searchDirection = direction;
    m_searchAddable = addable;

    const double keep{keepReach(m_rangeMetres)};
    for (auto live{m_livePatches.begin()}; live != m_livePatches.end();) {
        if (m_grid.nearestDistance(live->first, direction) > keep) {
            m_graphics->removeScatterPatch(live->second);
            live = m_livePatches.erase(live);
        } else {
            ++live;
        }
    }

    m_pendingPatches.clear();
    if (!addable) {
        return;
    }
    for (const PropPatchKey& key :
         m_grid.patchesNear(direction, m_rangeMetres + k_searchStepMetres)) {
        if (!m_livePatches.contains(key)) {
            m_pendingPatches.emplace_back(m_grid.nearestDistance(key, direction), key);
        }
    }
    // Furthest first; ties by key, so the order is deterministic
    std::sort(m_pendingPatches.begin(), m_pendingPatches.end(),
              std::greater<std::pair<double, PropPatchKey>>{});
}

void PlanetPropsGraphics::addPending() {
    for (uint32_t added{0}; added < k_patchesPerFrame && !m_pendingPatches.empty(); ++added) {
        // Sized to never happen; guards against a throw from addScatterPatch
        assert(m_livePatches.size() < m_maxPatches && "the set's patch room was undersized");
        if (m_livePatches.size() >= m_maxPatches) {
            m_pendingPatches.clear();
            return;
        }

        const PropPatchKey key{m_pendingPatches.back().second};
        m_pendingPatches.pop_back();
        const auto [boundsCentre, boundsRadius] = patchBounds(key);
        m_livePatches.emplace(
            key, m_graphics->addScatterPatch(
                     m_instance, m_grid.patchOrigin(key), boundsCentre, boundsRadius,
                     glm::uvec4{key.m_face, key.m_column, key.m_row, k_seed}));
    }
}

std::pair<glm::dvec3, double> PlanetPropsGraphics::patchBounds(const PropPatchKey& key) const {
    // Corners, then the middle
    const glm::dvec2 samples[5]{{0.0, 0.0}, {1.0, 0.0}, {0.0, 1.0}, {1.0, 1.0}, {0.5, 0.5}};
    glm::dvec3 ground[5]{};
    glm::dvec3 centre{0.0};
    for (size_t sample{0}; sample < 5; ++sample) {
        ground[sample] = m_surface->surfacePoint(
            m_surface->getRadius() * m_grid.gridDirection(key.m_face,
                                                          key.m_column + samples[sample].x,
                                                          key.m_row + samples[sample].y));
        centre += ground[sample] / 5.0;
    }

    double spread{0.0};
    for (const glm::dvec3& point : ground) {
        spread = std::max(spread, glm::length(point - centre));
    }
    return {centre,
            1.5 * spread + (k_propMinScale + k_propScaleSpan) * k_treeHeightMetres};
}

void PlanetPropsGraphics::removeAll() {
    for (const auto& [key, patch] : m_livePatches) {
        m_graphics->removeScatterPatch(patch);
    }
    m_livePatches.clear();
    m_pendingPatches.clear();
    m_searchDirection.reset();
}
