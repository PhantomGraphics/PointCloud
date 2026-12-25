#include "PointCloudApp.h"

#include "PointCloud/Core/IO/PointCloudFileLoader.h"
#include "GSPointPresenter.h"

#include "../Core/Gaussian/GSPointCloud.h"
#include "CGLib/File/Core/PlyStream.h"

#include <algorithm>
#include <array>
#include <cfloat>
#include <filesystem>
#include <fstream>
#include <string>

namespace Phantom::VPC {

namespace {

bool isGaussianSplatPly(const std::filesystem::path& filename)
{
    std::ifstream stream(filename, std::ios::binary);
    File::PlyHeader header;
    if (!stream || !File::readPlyHeader(stream, header)) return false;

    const auto vertex = std::find_if(header.elements.begin(), header.elements.end(),
        [](const File::PlyElement& element) { return element.name == "vertex"; });
    if (vertex == header.elements.end()) return false;

    constexpr std::array required{"f_dc_0", "opacity", "scale_0", "rot_0"};
    return std::all_of(required.begin(), required.end(), [&](const char* name) {
        return std::any_of(vertex->fields.begin(), vertex->fields.end(),
            [&](const File::PlyField& field) { return !field.countType && field.name == name; });
    });
}

} // namespace

// ============================================================
//  Construction
// ============================================================

PointCloudApp::PointCloudApp(int width, int height, const std::string& title)
    : VkAppBase(width, height, title)
{
    renderer_.setWorld(&world_);

    sceneListPanel_.init(
        &world_,
        renderer_.getActiveSceneIdPtr(),
        [this]() { syncRenderer(); },
        [this]() { renderer_.notifySceneSelectionChanged(); });

    processPanel_.init(
        &world_,
        renderer_.getActiveSceneIdPtr(),
        [this]() { syncRenderer(); },
        [this](int id) { selectScene(id); });

    importExportPanel_.init(
        &renderer_,
        [this](const std::string& p, std::string& e) { return loadPointCloudFromFile(p, e); },
        [this](const std::string& p, std::string& e) { return savePointCloudToFile(p, e); });

    menu_.init(&controlHost_, &processPanel_);

    dispatcher_.setWorld(&world_);
    dispatcher_.setActiveSceneIdRef(renderer_.getActiveSceneIdPtr());
    dispatcher_.setOnWorldChanged([this](int id) {
        renderer_.setActiveSceneId(id);  // re-flag dirty; id already == shared value
        syncRenderer();
    });
    scenarioBrowser_.setHost(this);
    scenarioBrowser_.setDefaultFolder("scenarios");

    // Standard screen: render area + menu + Command + Outliner. The tabbed
    // Control window stays hidden until opened from the menus / outliner.
    shell_.setDispatcher(&dispatcher_);
    shell_.setOutlinerProvider([this] {
        std::vector<ViewShell::OutlinerItem> items;
        const int active = renderer_.getActiveSceneId();
        for (const auto& s : world_.getScenes()) {
            const int id = s->getId();
            items.push_back({static_cast<uint64_t>(id),
                s->getName() + " (" + std::to_string(s->getSize()) + " pts" +
                    (s->isVisible() ? ")" : ", hidden)"),
                "Scenes", id == active ? 1 : 0});
        }
        return items;
    });
    shell_.setSelectionHandler([this](uint64_t id) { selectScene(static_cast<int>(id)); });
    shell_.setOpenHandler([this](const std::string& panel) {
        if (panel == "Scenes") {
            controlHost_.setPage(ControlPage::Scenes);
            controlHost_.setVisible(true);
        }
    });

    registerControlPages();
    controlHost_.setStatusDrawer([this]() { drawStatusArea(); });
    controlHost_.setProcessAccessors(
        [this]() { return static_cast<int>(processPanel_.getProcess()); },
        [this](int id) {
            processPanel_.setProcess(
                (id >= 0 && id < kProcessCount) ? static_cast<ProcessId>(id)
                                                : ProcessId::None);
        });
    controlHost_.setLayoutFile("pointcloudview_control_layout.ini");

    add(&renderer_);
    add(&controlHost_);
}

void PointCloudApp::registerControlPages()
{
    scenesEmbed_.setFunction([this]() { sceneListPanel_.onImGui(); });
    renderingEmbed_.setFunction([this]() { renderer_.drawImGuiControls(); });
    // ScenarioBrowserPanel lives in CGLib and cannot derive from the
    // PointCloudView-local IEmbeddedPanel, so bridge it through a callable.
    scenarioBrowserEmbed_.setFunction([this]() { scenarioBrowser_.drawEmbedded(); });

    controlHost_.registerPage(ControlPage::Scenes,          &scenesEmbed_);
    controlHost_.registerPage(ControlPage::Rendering,       &renderingEmbed_);
    controlHost_.registerPage(ControlPage::Processing,      &processPanel_);
    controlHost_.registerPage(ControlPage::ImportExport,    &importExportPanel_);
    controlHost_.registerPage(ControlPage::ScenarioBrowser, &scenarioBrowserEmbed_);
}

// ============================================================
//  Public API
// ============================================================

bool PointCloudApp::loadPointCloudFromFile(const std::string& path,
                                            std::string& errorMessage)
{
    errorMessage.clear();
    const auto ext = std::filesystem::path(path).extension().string();
    if (ext == ".ply" && isGaussianSplatPly(path)) {
        Phantom::PointCloud::GSPointCloud gsCloud;
        if (!gsCloud.readFromFile(path)) {
            errorMessage = "Failed to read GS-PLY";
            return false;
        }

        auto splats = GSPointPresenter::build(gsCloud);
        const auto name = std::filesystem::path(path).filename().string();
        auto* scene = world_.addScene(name);
        scene->setGSSplats(splats);
        for (const auto& s : splats)
            scene->add(glm::vec3(s.centerSize), glm::vec3(s.color));

        renderer_.setActiveSceneId(scene->getId());
        renderer_.setRenderMode(
            renderer_.isGaussianSplattingAvailable()
            ? PointCloudRenderer::RenderMode::GaussianSplatting
            : PointCloudRenderer::RenderMode::Point);
        syncRenderer();
        return true;
    }

    Phantom::PC::PointCloudColoredData data;
    if (!Phantom::PC::loadPointCloud(path, data, errorMessage))
        return false;
    const auto name = std::filesystem::path(path).filename().string();
    auto* scene = world_.addScene(name);
    for (size_t i = 0; i < data.size(); ++i)
        scene->add(data.positions[i], data.colors[i]);
    renderer_.setActiveSceneId(scene->getId());
    syncRenderer();
    return true;
}

bool PointCloudApp::savePointCloudToFile(const std::string& path,
                                          std::string& errorMessage) const
{
    errorMessage.clear();
    const auto& pts = renderer_.getCurrentPoints();
    Phantom::PC::PointCloudColoredData data;
    data.positions.reserve(pts.size());
    data.colors.reserve(pts.size());
    for (const auto& v : pts) {
        data.positions.push_back(v.pos);
        data.colors.push_back(v.color);
    }
    return Phantom::PC::savePointCloud(path, data, errorMessage);
}

bool PointCloudApp::loadScenario(const std::string& jsonPath) {
    // Scenario runs must not read or write any interactive layout state.
    setCaptureMode(true);
    disableInteractiveLayoutPersistence();
    return runner_.load(jsonPath);
}

// ============================================================
//  VkAppBase hooks
// ============================================================

void PointCloudApp::onInit() {
    {
        static constexpr auto kSh = "shaders/";
        PointCloudRenderer::Shaders s;
        s.pointVert = ::Phantom::VKG::loadSPVRepo(std::string(kSh) + "point.vert.spv");
        s.pointFrag = ::Phantom::VKG::loadSPVRepo(std::string(kSh) + "point.frag.spv");
        s.gsVert    = ::Phantom::VKG::loadSPVRepo(std::string(kSh) + "gs_splat.vert.spv");
        s.gsFrag    = ::Phantom::VKG::loadSPVRepo(std::string(kSh) + "gs_splat.frag.spv");
        s.gsComp    = ::Phantom::VKG::loadSPVRepo(std::string(kSh) + "gs_sort.comp.spv");
        s.lineVert  = ::Phantom::VKG::loadSPVRepo(std::string(kSh) + "line.vert.spv");
        s.lineFrag  = ::Phantom::VKG::loadSPVRepo(std::string(kSh) + "line.frag.spv");
        s.triVert   = ::Phantom::VKG::loadSPVRepo(std::string(kSh) + "triangle.vert.spv");
        s.triFrag   = ::Phantom::VKG::loadSPVRepo(std::string(kSh) + "triangle.frag.spv");
        renderer_.setShaders(std::move(s));
    }
    ::Phantom::VKG::VkAppBase::onInit();
    renderer_.setExtent(getExtent());
    setupCallbacks();
}

void PointCloudApp::onSwapChainCreated() {
    renderer_.setExtent(getExtent());
}

void PointCloudApp::onUpdate(uint32_t frameIndex) {
    dispatcher_.processQueue();

    // Single place that collects responses: first the ones for commands typed
    // into the Command window, the rest belong to the running scenario.
    auto responses = dispatcher_.collectResponses();
    shell_.consumeResponses(responses);
    shell_.setScenarioActive(runner_.isActive());

    // Keep the Scenario Browser's GUI run-queue advancing every frame, even
    // when its page is not the one currently shown in the Control window.
    scenarioBrowser_.pumpQueue();

    if (runner_.isActive()) {
        if (runner_.tick(shell_.scenarioDispatcher(), responses)) {
            if (runner_.hasFailed()) {
                fprintf(stderr, "[Scenario] FAILED: %s\n", runner_.failMessage().c_str());
                exitCode_ = 1;
            } else {
                fprintf(stdout, "[Scenario] PASSED (%zu steps)\n", runner_.stepCount());
                exitCode_ = 0;
            }
            if (exitOnComplete_) getWindow().close();
        }
    } else {
    }

    ::Phantom::VKG::VkAppBase::onUpdate(frameIndex);
}

void PointCloudApp::onCleanup() {
    ::Phantom::VKG::VkAppBase::onCleanup();
}

void PointCloudApp::onImGuiReady() {
    // Context exists, imgui.ini is not read until the first frame.
    shell_.installSettings();
    if (captureMode_) {
        // No imgui.ini read/write: the captured frame must not depend on a
        // stray file from a previous interactive session.
        ImGui::GetIO().IniFilename = nullptr;
        controlHost_.setFixedLayout(true);
        disableInteractiveLayoutPersistence();
    }

    if (startupProcess_ >= 0 && startupProcess_ < kProcessCount) {
        processPanel_.setProcess(static_cast<ProcessId>(startupProcess_));
        controlHost_.setPage(ControlPage::Processing);
        controlHost_.setVisible(true);
    }
    if (startupPage_ >= 0 && startupPage_ < static_cast<int>(kControlPageCount)) {
        controlHost_.setPage(static_cast<ControlPage>(startupPage_));
        controlHost_.setVisible(true);
    }
}

void PointCloudApp::onImGui() {
    drawMenuBar();
    shell_.drawWindows();
    ::Phantom::VKG::VkAppBase::onImGui();
}

// ============================================================
//  Private
// ============================================================

void PointCloudApp::drawMenuBar() {
    if (!ImGui::BeginMainMenuBar()) return;

    if (ImGui::BeginMenu("File")) {
        if (ImGui::MenuItem("Import / Export...")) {
            controlHost_.setPage(ControlPage::ImportExport);
            controlHost_.setVisible(true);
        }
        ImGui::Separator();
        if (ImGui::MenuItem("Quit"))
            glfwSetWindowShouldClose(getWindow().get(), GLFW_TRUE);
        ImGui::EndMenu();
    }

    menu_.onImGuiMenuBar();

    if (ImGui::BeginMenu("View")) {
        if (ImGui::MenuItem("Control Window", nullptr, controlHost_.isVisible()))
            controlHost_.setVisible(!controlHost_.isVisible());
        ImGui::Separator();
        shell_.drawViewMenuItems();
        if (ImGui::MenuItem("Reset Layout")) {
            controlHost_.resetLayout();
            shell_.resetLayout();
        }
        ImGui::EndMenu();
    }

    ImGui::EndMainMenuBar();
}

void PointCloudApp::selectScene(int id) {
    renderer_.setActiveSceneId(id);
    renderer_.notifySceneSelectionChanged();
}

void PointCloudApp::drawStatusArea() {
    const int activeId = renderer_.getActiveSceneId();
    auto* scene = world_.findById(activeId);

    size_t totalPoints = 0, visiblePoints = 0;
    for (const auto& s : world_.getScenes()) {
        totalPoints += s->getSize();
        if (s->isVisible()) visiblePoints += s->getSize();
    }

    const char* mode =
        (renderer_.getRenderMode() == PointCloudRenderer::RenderMode::GaussianSplatting)
            ? "Gaussian Splatting" : "Point";

    // Target scene = what every process page acts on. Selectable from here so
    // you never have to leave the current page to switch it. This is distinct
    // from per-scene draw visibility (the Scenes page checkboxes).
    const std::string preview = scene ? scene->getName() : "(none selected)";
    ImGui::SetNextItemWidth(-FLT_MIN);
    if (ImGui::BeginCombo("##targetScene", preview.c_str())) {
        for (const auto& s : world_.getScenes()) {
            const int id = s->getId();
            const std::string label = s->getName() + " (id " +
                std::to_string(id) + ", " + std::to_string(s->getSize()) + " pts" +
                (s->isVisible() ? ")" : ", hidden)");
            if (ImGui::Selectable(label.c_str(), id == activeId))
                selectScene(id);
        }
        ImGui::EndCombo();
    }
    ImGui::SameLine();
    ImGui::TextDisabled("target");

    if (scene && !scene->isVisible())
        ImGui::TextColored(ImVec4(1.0f, 0.6f, 0.3f, 1.0f),
                           "Target scene is hidden (toggle it on the Scenes page).");

    ImGui::Text("%zu scene(s)  |  %zu pts total, %zu visible",
                world_.getScenes().size(), totalPoints, visiblePoints);
    ImGui::Text("Draw: %s  (%u pts shown)", mode, renderer_.getPointCount());

    if (!importExportPanel_.lastStatus().empty())
        ImGui::TextWrapped("Last I/O: %s", importExportPanel_.lastStatus().c_str());

    if (runner_.isActive())
        ImGui::Text("Scenario: running (%zu steps)", runner_.stepCount());
    else if (runner_.hasFailed())
        ImGui::TextWrapped("Scenario FAILED: %s", runner_.failMessage().c_str());
}

void PointCloudApp::syncRenderer() {
    renderer_.notifyWorldChanged();
}

void PointCloudApp::setupCallbacks() {
    auto& win = getWindow();
    // Camera input is ignored while ImGui owns the mouse and while a scenario
    // runs; a release is always forwarded so a drag can end.
    win.onMouseButton = [this](int button, int action, int) {
        if (button != 0) return;
        if (action == 1 && (ImGui::GetIO().WantCaptureMouse || runner_.isActive())) return;
        renderer_.handleMouseButton(action == 1);
    };
    win.onCursorPos = [this](double x, double y) {
        renderer_.handleMouseMove(x, y);
    };
    win.onScroll = [this](double, double dy) {
        if (ImGui::GetIO().WantCaptureMouse || runner_.isActive()) return;
        renderer_.handleScroll(dy);
    };
}

} // namespace VPC
