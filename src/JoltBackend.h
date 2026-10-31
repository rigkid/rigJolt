#pragma once

#include <memory>
#include "ISimBackend.h"

namespace rigkit {

/**
 * @brief Jolt fulfillment of `physics::ISimBackend`.
 * @details Hosts never include this header. `rigJolt::setup` registers it.
 */
class JoltBackend : public physics::ISimBackend {
  public:
	JoltBackend();
	~JoltBackend() override;
	void rebuild(MEcs& ecs) override;
	void step(MEcs& ecs, float dt) override;
	void writeback(MEcs& ecs) override;

  private:
	struct Impl;
	std::unique_ptr<Impl> m;
};

} // namespace rigkit
