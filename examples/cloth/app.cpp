#include "rendering/U_gladGlfw.h"

#include "app.h"

#include "core/RigKitEngine.h"
#include "core/pack/MPack.h"
#include "core/util/CommandLineArgs.h"
#include "CLight.h"
#include "CMesh.h"
#include "CSimCloth.h"
#include "CTransform.h"
#include "rig.h"
#include "rig3D.h"
#include "rigComponent.h"
#include "rigImGui.h"
#include "rigJolt.h"
#include "rigPhysics.h"
#include "rigProject.h"
#include "rigRender3D.h"
#include "rigSimComponent.h"
#include "rigSystems.h"
#include "simCreate.h"

#include <algorithm>
#include <spdlog/spdlog.h>
#include <vector>

#define STB_IMAGE_WRITE_STATIC
#define STB_IMAGE_WRITE_IMPLEMENTATION
#include "third_party/glfw/deps/stb_image_write.h"

void ClothApp::parseCommandLineArgs(const rigkit::CommandLineArgs& args) {
	IApp::parseCommandLineArgs(args);
	if (auto path = args.getValue("shot")) {
		m_shotPath = *path;
		m_shotAfter = 1.6f;
		settings().graphics.showFps = false;
	}
}

void ClothApp::setup() {
	spdlog::info("cloth - pinned sheet, floor, wind, falling sphere");
	m_engine->setClearColor(0.06f, 0.07f, 0.10f, 1.0f);

	auto* packs = m_engine->getPackManager();
	if (!packs) {
		return;
	}
	packs->registerPack<rigkit::rigComponent>();
	packs->registerPack<rigkit::rigProject>();
	packs->registerPack<rigkit::rigSimComponent>();
	packs->registerPack<rigkit::rigPhysics>();
	packs->registerPack<rigkit::rigJolt>();
	packs->registerPack<rigkit::rigSystems>();
	packs->registerPack<rigkit::rig3D>();
	packs->registerPack<rigkit::rigRender3D>();
	if (m_shotPath.empty()) {
		packs->registerPack<rigkit::rigImGui>();
	}
	packs->initAll();
	packs->setupAll();

	auto* ecs = m_engine->getECSManager();
	if (!ecs) {
		return;
	}

	rig::sim::makeWorld(*ecs);
	rig::sim::makeWind(*ecs, {0.45f, 0.05f, 0.15f}, 3.5f);
	rig::sim::makePlane(*ecs);
	auto clothEnt = rig::sim::makeCloth(*ecs, 24, 16, 0.22f, {-2.6f, 3.6f, -1.6f},
										rigkit::ecs::CSimCloth::Pin::TopRow);
	auto& cloth = ecs->getComponent<rigkit::ecs::CSimCloth>(clothEnt);
	cloth.down = {0.f, 0.f, 1.f};
	cloth.bendCompliance = 2e-2f;
	rig::sim::fillClothMesh(cloth, ecs->getComponent<rigkit::ecs::CMesh>(clothEnt));
	rig::sim::makeSphere(*ecs, {0.15f, 5.6f, 0.2f}, 0.38f, 1.2f, {0.f, -0.2f, 0.f});

	auto cam = rig::makeCamera(*ecs, {6.5f, 9.5f, 8.5f}, true, "cloth-camera");
	rig::lookAt(ecs->getComponent<rigkit::ecs::CTransform>(cam), {6.5f, 9.5f, 8.5f},
				{0.2f, 1.2f, 0.2f});

	auto light = rig::makeLight(*ecs, {6.f, 10.f, 8.f}, rigkit::ecs::CLight::Type::Directional,
								"cloth-light");
	rig::lookAt(ecs->getComponent<rigkit::ecs::CTransform>(light), {6.f, 10.f, 8.f},
				{0.6f, 2.0f, 0.f});
	auto& L = ecs->getComponent<rigkit::ecs::CLight>(light);
	L.intensity = 1.15f;
	L.ambient = 0.32f;
}

void ClothApp::update(float dt) {
	if (m_shotPath.empty() || m_shotAfter < 0.f) {
		return;
	}
	m_shotAccum += std::max(0.f, dt);
	if (m_shotAccum < m_shotAfter) {
		return;
	}

	const int fbW = m_engine->getFramebufferWidth();
	const int fbH = m_engine->getFramebufferHeight();
	if (fbW <= 0 || fbH <= 0) {
		return;
	}
	std::vector<unsigned char> rgba(static_cast<size_t>(fbW) * static_cast<size_t>(fbH) * 4u);
	glBindFramebuffer(GL_FRAMEBUFFER, 0);
	glReadBuffer(GL_FRONT);
	glPixelStorei(GL_PACK_ALIGNMENT, 1);
	glFinish();
	glReadPixels(0, 0, fbW, fbH, GL_RGBA, GL_UNSIGNED_BYTE, rgba.data());
	std::vector<unsigned char> flipped(rgba.size());
	const size_t row = static_cast<size_t>(fbW) * 4u;
	for (int y = 0; y < fbH; ++y) {
		const unsigned char* src = rgba.data() + static_cast<size_t>(fbH - 1 - y) * row;
		unsigned char* dst = flipped.data() + static_cast<size_t>(y) * row;
		std::copy(src, src + row, dst);
	}
	if (!stbi_write_png(m_shotPath.c_str(), fbW, fbH, 4, flipped.data(), static_cast<int>(row))) {
		spdlog::error("cloth --shot failed: {}", m_shotPath);
	} else {
		spdlog::info("cloth wrote {}", m_shotPath);
	}
	if (GLFWwindow* win = m_engine->getWindow()) {
		glfwSetWindowShouldClose(win, GLFW_TRUE);
	}
	m_shotAfter = -1.f;
}
