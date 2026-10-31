#include "rigJolt.h"

#include "core/pack/PackRegistry.h"
#include "JoltBackend.h"
#include "PhysicsBackend.h"

#include <memory>
#include <spdlog/spdlog.h>

namespace rigkit {

rigJolt::rigJolt() : IPack("rigJolt") {}

bool rigJolt::init() {
	spdlog::info("[rigJolt] init");
	return true;
}

void rigJolt::setup() {
	physics::setBackend(std::make_unique<JoltBackend>());
	spdlog::info("[rigJolt] registered JoltBackend");
}

} // namespace rigkit

namespace {
struct rigJoltRegistrar {
	rigJoltRegistrar() {
		rigkit::PackRegistry::instance().addFactory("rigJolt", []() {
			return std::shared_ptr<rigkit::IPack>(std::make_shared<rigkit::rigJolt>());
		});
	}
};
static rigJoltRegistrar rigJolt_auto_reg;
} // namespace
