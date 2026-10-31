#include "JoltBackend.h"

#include "CMesh.h"
#include "CRigidbody.h"
#include "CSimCloth.h"
#include "CSimPlane.h"
#include "CSimShape.h"
#include "CSimWind.h"
#include "CSimWorld.h"
#include "CTransform.h"
#include "MeshFaces.h"

#include <glm/gtc/quaternion.hpp>
// clang-format off
#include <Jolt/Jolt.h>
#include <Jolt/Core/Factory.h>
#include <Jolt/Core/JobSystemSingleThreaded.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Body/BodyLock.h>
#include <Jolt/Physics/Collision/Shape/PlaneShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/Physics/SoftBody/SoftBodyCreationSettings.h>
#include <Jolt/Physics/SoftBody/SoftBodyMotionProperties.h>
#include <Jolt/Physics/SoftBody/SoftBodySharedSettings.h>
#include <Jolt/RegisterTypes.h>
// clang-format on

#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <memory>
#include <spdlog/spdlog.h>
#include <unordered_map>
#include <unordered_set>
#include <vector>

JPH_SUPPRESS_WARNINGS

namespace rigkit {
namespace {

using JPH::Body;
using JPH::BodyCreationSettings;
using JPH::BodyID;
using JPH::BodyInterface;
using JPH::BodyLockRead;
using JPH::BodyLockWrite;
using JPH::BroadPhaseLayer;
using JPH::BroadPhaseLayerInterface;
using JPH::cMaxPhysicsJobs;
using JPH::EActivation;
using JPH::EMotionType;
using JPH::EOverrideMassProperties;
using JPH::Factory;
using JPH::Float3;
using JPH::JobSystemSingleThreaded;
using JPH::ObjectLayer;
using JPH::ObjectLayerPairFilter;
using JPH::ObjectVsBroadPhaseLayerFilter;
using JPH::PhysicsSystem;
using JPH::Plane;
using JPH::PlaneShapeSettings;
using JPH::Quat;
using JPH::RegisterDefaultAllocator;
using JPH::RegisterTypes;
using JPH::RVec3;
using JPH::RVec3Arg;
using JPH::SoftBodyCreationSettings;
using JPH::SoftBodyMotionProperties;
using JPH::SoftBodySharedSettings;
using JPH::SphereShape;
using JPH::TempAllocatorImpl;
using JPH::uint;
using JPH::UnregisterTypes;
using JPH::Vec3;
using JPH::Vec3Arg;

void traceImpl(const char* fmt, ...) {
	char buf[1024];
	va_list args;
	va_start(args, fmt);
	vsnprintf(buf, sizeof(buf), fmt, args);
	va_end(args);
	spdlog::info("[Jolt] {}", buf);
}

#ifdef JPH_ENABLE_ASSERTS
bool assertFailed(const char* expr, const char* msg, const char* file, unsigned line) {
	spdlog::error("[Jolt] assert {} {} ({}:{})", expr, msg ? msg : "", file, line);
	return false;
}
#endif

namespace Layers {
constexpr ObjectLayer kNonMoving = 0;
constexpr ObjectLayer kMoving = 1;
constexpr ObjectLayer kCount = 2;
} // namespace Layers

namespace BpLayers {
const BroadPhaseLayer kNonMoving(0);
const BroadPhaseLayer kMoving(1);
constexpr unsigned kCount = 2;
} // namespace BpLayers

class ObjectLayerPairFilterImpl : public ObjectLayerPairFilter {
  public:
	bool ShouldCollide(ObjectLayer a, ObjectLayer b) const override {
		if (a == Layers::kNonMoving) {
			return b == Layers::kMoving;
		}
		if (a == Layers::kMoving) {
			return true;
		}
		return false;
	}
};

class BPLayerInterfaceImpl final : public BroadPhaseLayerInterface {
  public:
	BPLayerInterfaceImpl() {
		mMap[Layers::kNonMoving] = BpLayers::kNonMoving;
		mMap[Layers::kMoving] = BpLayers::kMoving;
	}
	uint GetNumBroadPhaseLayers() const override { return BpLayers::kCount; }
	BroadPhaseLayer GetBroadPhaseLayer(ObjectLayer layer) const override { return mMap[layer]; }
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
	const char* GetBroadPhaseLayerName(BroadPhaseLayer layer) const override {
		if (layer == BpLayers::kNonMoving) {
			return "NON_MOVING";
		}
		return "MOVING";
	}
#endif
  private:
	BroadPhaseLayer mMap[Layers::kCount];
};

class ObjectVsBroadPhaseLayerFilterImpl : public ObjectVsBroadPhaseLayerFilter {
  public:
	bool ShouldCollide(ObjectLayer a, BroadPhaseLayer b) const override {
		if (a == Layers::kNonMoving) {
			return b == BpLayers::kMoving;
		}
		return true;
	}
};

Vec3 toVec(const glm::vec3& v) {
	return Vec3(v.x, v.y, v.z);
}
RVec3 toRVec(const glm::vec3& v) {
	return RVec3(v.x, v.y, v.z);
}
glm::vec3 toGlm(Vec3Arg v) {
	return {v.GetX(), v.GetY(), v.GetZ()};
}

uint64_t mix64(uint64_t h, uint64_t v) {
	h ^= v + 0x9e3779b97f4a7c15ULL + (h << 6) + (h >> 2);
	return h;
}

uint64_t bits(float f) {
	uint32_t u = 0;
	std::memcpy(&u, &f, sizeof(u));
	return u;
}

uint64_t bits3(const glm::vec3& v) {
	return mix64(mix64(bits(v.x), bits(v.y)), bits(v.z));
}

uint64_t hashCloth(const ecs::CSimCloth& c) {
	uint64_t h = mix64(static_cast<uint64_t>(c.cols), static_cast<uint64_t>(c.rows));
	h = mix64(h, bits(c.spacing));
	h = mix64(h, bits3(c.origin));
	h = mix64(h, bits3(c.right));
	h = mix64(h, bits3(c.down));
	h = mix64(h, static_cast<uint64_t>(c.pin));
	h = mix64(h, bits(c.invMass));
	h = mix64(h, bits(c.structuralCompliance));
	h = mix64(h, bits(c.shearCompliance));
	h = mix64(h, bits(c.bendCompliance));
	return h;
}

uint64_t hashPlane(const ecs::CSimPlane& p) {
	uint64_t h = bits3(p.normal);
	h = mix64(h, bits(p.offset));
	h = mix64(h, bits(p.friction));
	h = mix64(h, bits(p.restitution));
	return h;
}

uint64_t hashRigid(const ecs::CRigidbody& b, const ecs::CSimShape& s) {
	uint64_t h = bits(b.mass);
	h = mix64(h, bits(b.drag));
	h = mix64(h, static_cast<uint64_t>(s.kind));
	h = mix64(h, bits(s.radius));
	h = mix64(h, bits3(s.halfExtents));
	h = mix64(h, bits(s.friction));
	h = mix64(h, bits(s.restitution));
	h = mix64(h, b.hasGravity ? 1 : 0);
	h = mix64(h, bits3(b.gravity));
	return h;
}

uint32_t entityKey(entt::entity e) {
	return static_cast<uint32_t>(e);
}

} // namespace

struct JoltBackend::Impl {
	enum class Kind { Cloth, Rigid, Plane };

	struct Record {
		BodyID id;
		uint64_t hash = 0;
		Kind kind = Kind::Rigid;
		bool gravityOverride = false;
		glm::vec3 gravity{0.f};
		float mass = 1.f;
	};

	Impl() {
		RegisterDefaultAllocator();
		JPH::Trace = traceImpl;
		JPH_IF_ENABLE_ASSERTS(JPH::AssertFailed = assertFailed;)
		Factory::sInstance = new Factory();
		RegisterTypes();
		mTemp = std::make_unique<TempAllocatorImpl>(16 * 1024 * 1024);
		mJobs.Init(static_cast<unsigned>(cMaxPhysicsJobs));
		mSystem.Init(1024, 0, 1024, 1024, mBroadPhase, mObjVsBp, mObjPair);
	}

	~Impl() {
		destroyAll();
		UnregisterTypes();
		delete Factory::sInstance;
		Factory::sInstance = nullptr;
	}

	void destroyBody(BodyID id) {
		if (id.IsInvalid()) {
			return;
		}
		BodyInterface& bi = mSystem.GetBodyInterface();
		if (bi.IsAdded(id)) {
			bi.RemoveBody(id);
		}
		bi.DestroyBody(id);
	}

	void destroyAll() {
		for (auto& [k, rec] : mBodies) {
			destroyBody(rec.id);
		}
		mBodies.clear();
	}

	BodyID makeCloth(MEcs& ecs, entt::entity e, const ecs::CSimCloth& cloth) {
		const int cols = std::max(2, cloth.cols);
		const int rows = std::max(2, cloth.rows);
		const float spacing = std::max(1e-4f, cloth.spacing);
		auto settings = new SoftBodySharedSettings();
		settings->mVertices.resize(static_cast<size_t>(cols * rows));
		for (int r = 0; r < rows; ++r) {
			for (int c = 0; c < cols; ++c) {
				const glm::vec3 local = cloth.right * (spacing * static_cast<float>(c)) +
										cloth.down * (spacing * static_cast<float>(r));
				float inv = std::max(0.f, cloth.invMass);
				if (r == 0) {
					if (cloth.pin == ecs::CSimCloth::Pin::TopRow) {
						inv = 0.f;
					} else if (cloth.pin == ecs::CSimCloth::Pin::TopCorners &&
							   (c == 0 || c == cols - 1)) {
						inv = 0.f;
					}
				}
				settings->mVertices[static_cast<size_t>(r * cols + c)] =
					SoftBodySharedSettings::Vertex(Float3(local.x, local.y, local.z),
												   Float3(0, 0, 0), inv);
			}
		}
		for (int r = 0; r + 1 < rows; ++r) {
			for (int c = 0; c + 1 < cols; ++c) {
				const uint32_t i00 = static_cast<uint32_t>(r * cols + c);
				const uint32_t i10 = i00 + 1;
				const uint32_t i01 = static_cast<uint32_t>((r + 1) * cols + c);
				const uint32_t i11 = i01 + 1;
				settings->AddFace(SoftBodySharedSettings::Face(i00, i01, i10));
				settings->AddFace(SoftBodySharedSettings::Face(i10, i01, i11));
			}
		}
		SoftBodySharedSettings::VertexAttributes va(cloth.structuralCompliance,
													cloth.shearCompliance, cloth.bendCompliance);
		settings->CreateConstraints(&va, 1, SoftBodySharedSettings::EBendType::Distance);
		settings->mVertexRadius = std::min(0.03f, spacing * 0.12f);
		settings->Optimize();

		SoftBodyCreationSettings create(settings, toRVec(cloth.origin), Quat::sIdentity(),
										Layers::kMoving);
		create.mUpdatePosition = false;
		create.mMakeRotationIdentity = true;
		create.mAllowSleeping = false;
		create.mFriction = 0.3f;
		create.mUserData = entityKey(e);
		return mSystem.GetBodyInterface().CreateAndAddSoftBody(create, EActivation::Activate);
	}

	BodyID makePlane(const ecs::CSimPlane& plane) {
		glm::vec3 n = plane.normal;
		const float nlen = glm::length(n);
		if (nlen < 1e-6f) {
			n = {0.f, 1.f, 0.f};
		} else {
			n /= nlen;
		}
		PlaneShapeSettings shape(Plane(toVec(n), -plane.offset), nullptr, 40.f);
		shape.SetEmbedded();
		auto result = shape.Create();
		if (result.HasError()) {
			spdlog::error("[rigJolt] plane shape: {}", result.GetError());
			return BodyID();
		}
		BodyCreationSettings settings(result.Get(), RVec3::sZero(), Quat::sIdentity(),
									  EMotionType::Static, Layers::kNonMoving);
		settings.mFriction = plane.friction;
		settings.mRestitution = plane.restitution;
		return mSystem.GetBodyInterface().CreateAndAddBody(settings, EActivation::DontActivate);
	}

	BodyID makeSphere(MEcs& ecs, entt::entity e, const ecs::CRigidbody& body,
					  const ecs::CSimShape& shape) {
		if (shape.kind != ecs::CSimShape::Kind::Sphere) {
			static bool warned = false;
			if (!warned) {
				warned = true;
				spdlog::warn("[rigJolt] CSimShape::Box is reserved and not built");
			}
			return BodyID();
		}
		glm::vec3 pos{0.f, 0.f, 0.f};
		if (ecs.hasComponent<ecs::CTransform>(e)) {
			pos = ecs.getComponent<ecs::CTransform>(e).position;
		}
		BodyCreationSettings settings(new SphereShape(std::max(1e-4f, shape.radius)), toRVec(pos),
									  Quat::sIdentity(), EMotionType::Dynamic, Layers::kMoving);
		settings.mFriction = shape.friction;
		settings.mRestitution = shape.restitution;
		settings.mLinearDamping = std::clamp(body.drag, 0.f, 1.f);
		settings.mOverrideMassProperties = EOverrideMassProperties::CalculateInertia;
		settings.mMassPropertiesOverride.mMass = std::max(1e-4f, body.mass);
		if (body.hasGravity) {
			settings.mGravityFactor = 0.f;
		}
		settings.mUserData = entityKey(e);
		BodyInterface& bi = mSystem.GetBodyInterface();
		BodyID id = bi.CreateAndAddBody(settings, EActivation::Activate);
		bi.SetLinearVelocity(id, toVec(body.velocity));
		return id;
	}

	void sync(MEcs& ecs) {
		std::unordered_set<uint32_t> live;
		auto keep = [&](entt::entity e, uint64_t hash, Kind kind, auto&& create) {
			const uint32_t key = entityKey(e);
			live.insert(key);
			auto it = mBodies.find(key);
			if (it != mBodies.end() && it->second.hash == hash && it->second.kind == kind) {
				return;
			}
			if (it != mBodies.end()) {
				destroyBody(it->second.id);
				mBodies.erase(it);
			}
			Record rec;
			rec.id = create();
			rec.hash = hash;
			rec.kind = kind;
			if (rec.id.IsInvalid()) {
				spdlog::error("[rigJolt] failed to create {} body", static_cast<int>(kind));
				return;
			}
			mBodies[key] = rec;
			mDirtyBroadPhase = true;
		};

		for (auto e : ecs.view<ecs::CSimCloth>()) {
			const auto& cloth = ecs.getComponent<ecs::CSimCloth>(e);
			keep(e, hashCloth(cloth), Kind::Cloth, [&] { return makeCloth(ecs, e, cloth); });
		}
		for (auto e : ecs.view<ecs::CSimPlane>()) {
			const auto& plane = ecs.getComponent<ecs::CSimPlane>(e);
			keep(e, hashPlane(plane), Kind::Plane, [&] { return makePlane(plane); });
		}
		for (auto e : ecs.view<ecs::CRigidbody, ecs::CSimShape>()) {
			const auto& body = ecs.getComponent<ecs::CRigidbody>(e);
			const auto& shape = ecs.getComponent<ecs::CSimShape>(e);
			keep(e, hashRigid(body, shape), Kind::Rigid,
				 [&] { return makeSphere(ecs, e, body, shape); });
			auto it = mBodies.find(entityKey(e));
			if (it != mBodies.end()) {
				it->second.gravityOverride = body.hasGravity;
				it->second.gravity = body.gravity;
				it->second.mass = std::max(1e-4f, body.mass);
			}
		}

		std::vector<uint32_t> dead;
		for (const auto& [key, rec] : mBodies) {
			if (!live.count(key)) {
				dead.push_back(key);
			}
		}
		for (uint32_t key : dead) {
			destroyBody(mBodies[key].id);
			mBodies.erase(key);
			mDirtyBroadPhase = true;
		}
		if (mDirtyBroadPhase) {
			mSystem.OptimizeBroadPhase();
			mDirtyBroadPhase = false;
		}
	}

	glm::vec3 worldGravity(MEcs& ecs) const {
		for (auto e : ecs.view<ecs::CSimWorld>()) {
			return ecs.getComponent<ecs::CSimWorld>(e).gravity;
		}
		return {0.f, -9.81f, 0.f};
	}

	int worldSubsteps(MEcs& ecs) const {
		for (auto e : ecs.view<ecs::CSimWorld>()) {
			return std::max(1, ecs.getComponent<ecs::CSimWorld>(e).substeps);
		}
		return 8;
	}

	glm::vec3 windAccel(MEcs& ecs) const {
		glm::vec3 w{0.f, 0.f, 0.f};
		for (auto e : ecs.view<ecs::CSimWind>()) {
			const auto& wind = ecs.getComponent<ecs::CSimWind>(e);
			w += wind.direction * wind.strength;
		}
		return w;
	}

	BPLayerInterfaceImpl mBroadPhase;
	ObjectVsBroadPhaseLayerFilterImpl mObjVsBp;
	ObjectLayerPairFilterImpl mObjPair;
	std::unique_ptr<TempAllocatorImpl> mTemp;
	JobSystemSingleThreaded mJobs;
	PhysicsSystem mSystem;
	std::unordered_map<uint32_t, Record> mBodies;
	bool mDirtyBroadPhase = false;
};

JoltBackend::JoltBackend() {
	RegisterDefaultAllocator();
	m = std::make_unique<Impl>();
}

JoltBackend::~JoltBackend() = default;

void JoltBackend::rebuild(MEcs& ecs) {
	m->sync(ecs);
}

void JoltBackend::step(MEcs& ecs, float dt) {
	dt = std::clamp(dt, 0.f, 0.05f);
	if (dt <= 1e-6f) {
		return;
	}
	const glm::vec3 g = m->worldGravity(ecs);
	m->mSystem.SetGravity(toVec(g));
	const glm::vec3 wind = m->windAccel(ecs);
	BodyInterface& bi = m->mSystem.GetBodyInterface();
	for (auto& [key, rec] : m->mBodies) {
		if (rec.kind == Impl::Kind::Rigid && rec.gravityOverride) {
			bi.AddForce(rec.id, toVec(rec.gravity * rec.mass));
		}
		if (rec.kind != Impl::Kind::Cloth) {
			continue;
		}
		BodyLockWrite lock(m->mSystem.GetBodyLockInterface(), rec.id);
		if (!lock.Succeeded()) {
			continue;
		}
		Body& body = lock.GetBody();
		if (!body.IsSoftBody()) {
			continue;
		}
		auto* mp = static_cast<SoftBodyMotionProperties*>(body.GetMotionProperties());
		const Vec3 add = toVec(wind * dt);
		for (auto& v : mp->GetVertices()) {
			if (v.mInvMass > 0.f) {
				v.mVelocity += add;
			}
		}
	}
	m->mSystem.Update(dt, m->worldSubsteps(ecs), m->mTemp.get(), &m->mJobs);
}

void JoltBackend::writeback(MEcs& ecs) {
	auto& reg = ecs.registry();
	BodyInterface& bi = m->mSystem.GetBodyInterface();
	for (auto& [key, rec] : m->mBodies) {
		const auto e = static_cast<entt::entity>(key);
		if (!reg.valid(e)) {
			continue;
		}
		if (rec.kind == Impl::Kind::Rigid && ecs.hasComponent<ecs::CTransform>(e)) {
			auto& xf = ecs.getComponent<ecs::CTransform>(e);
			xf.position = toGlm(bi.GetPosition(rec.id));
			const Quat q = bi.GetRotation(rec.id);
			xf.setRotationQuat(glm::quat(q.GetW(), q.GetX(), q.GetY(), q.GetZ()));
			continue;
		}
		if (rec.kind != Impl::Kind::Cloth || !ecs.hasComponent<ecs::CMesh>(e)) {
			continue;
		}
		BodyLockRead lock(m->mSystem.GetBodyLockInterface(), rec.id);
		if (!lock.Succeeded()) {
			continue;
		}
		const Body& body = lock.GetBody();
		if (!body.IsSoftBody()) {
			continue;
		}
		const auto* mp = static_cast<const SoftBodyMotionProperties*>(body.GetMotionProperties());
		auto& mesh = ecs.getComponent<ecs::CMesh>(e);
		const auto& verts = mp->GetVertices();
		if (mesh.positions.size() != verts.size()) {
			mesh.positions.resize(verts.size());
		}
		const glm::vec3 bodyPos = toGlm(bi.GetPosition(rec.id));
		const Quat q = bi.GetRotation(rec.id);
		const glm::quat rot(q.GetW(), q.GetX(), q.GetY(), q.GetZ());
		glm::vec3 meshOrigin{0.f};
		if (ecs.hasComponent<ecs::CTransform>(e)) {
			meshOrigin = ecs.getComponent<ecs::CTransform>(e).position;
		}
		for (size_t i = 0; i < verts.size(); ++i) {
			mesh.positions[i] =
				bodyPos + glm::mat3_cast(rot) * toGlm(verts[i].mPosition) - meshOrigin;
		}
		rigkit::ecs::meshFinishFaces(mesh);
		++mesh.revision;
	}
}

} // namespace rigkit
