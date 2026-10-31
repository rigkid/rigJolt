#pragma once
#include <string>
#include "core/U_core.h"

class ClothApp : public rigkit::IApp {
  public:
	ClothApp() {
		window().width = 800;
		window().height = 600;
		window().title = "rigJolt - cloth";
	}
	void parseCommandLineArgs(const rigkit::CommandLineArgs& args) override;
	void setup() override;
	void update(float dt) override;
	void draw() override {}

  private:
	std::string m_shotPath;
	float m_shotAfter = -1.f;
	float m_shotAccum = 0.f;
};
