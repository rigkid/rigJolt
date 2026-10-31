#pragma once

#include "core/pack/IPack.h"

namespace rigkit {

/**
 * @brief Jolt Physics leaf. Registers `JoltBackend` on **rigPhysics**.
 */
class rigJolt : public IPack {
  public:
	rigJolt();
	bool init() override;
	void setup() override;
};

} // namespace rigkit
