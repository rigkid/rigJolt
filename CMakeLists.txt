file(READ "${CMAKE_CURRENT_LIST_DIR}/pack.json" PACK_JSON)
string(JSON PACK_NAME GET "${PACK_JSON}" name)

if(NOT TARGET rigPhysics)
	if(DEFINED RIGKIT_ROOT AND NOT RIGKIT_ROOT STREQUAL "")
		set(_dep_dir "${RIGKIT_ROOT}/packs/rigPhysics")
	else()
		set(_dep_dir "${CMAKE_SOURCE_DIR}/packs/rigPhysics")
	endif()
	if(EXISTS "${_dep_dir}/CMakeLists.txt")
		add_subdirectory("${_dep_dir}" "${CMAKE_BINARY_DIR}/packs/rigPhysics")
	else()
		message(FATAL_ERROR "rigJolt requires rigPhysics under packs/rigPhysics")
	endif()
endif()

set(JOLT_SRC "${CMAKE_CURRENT_LIST_DIR}/third_party/Jolt")
if(NOT TARGET Jolt)
	if(NOT EXISTS "${JOLT_SRC}/Build/CMakeLists.txt")
		include(FetchContent)
		FetchContent_Declare(JoltPhysics
			GIT_REPOSITORY https://github.com/jrouwe/JoltPhysics.git
			GIT_TAG v5.3.0
			GIT_SHALLOW TRUE
			SOURCE_DIR "${JOLT_SRC}"
		)
		FetchContent_Populate(JoltPhysics)
	endif()
	set(INTERPROCEDURAL_OPTIMIZATION OFF CACHE BOOL "" FORCE)
	set(ENABLE_ALL_WARNINGS OFF CACHE BOOL "" FORCE)
	set(ENABLE_INSTALL OFF CACHE BOOL "" FORCE)
	set(FLOATING_POINT_EXCEPTIONS_ENABLED OFF CACHE BOOL "" FORCE)
	set(DEBUG_RENDERER_IN_DEBUG_AND_RELEASE OFF CACHE BOOL "" FORCE)
	set(PROFILER_IN_DEBUG_AND_RELEASE OFF CACHE BOOL "" FORCE)
	set(OVERRIDE_CXX_FLAGS OFF CACHE BOOL "" FORCE)
	set(USE_STATIC_MSVC_RUNTIME_LIBRARY OFF CACHE BOOL "" FORCE)
	set(ENABLE_OBJECT_STREAM OFF CACHE BOOL "" FORCE)
	set(CROSS_PLATFORM_DETERMINISTIC OFF CACHE BOOL "" FORCE)
	set(CPP_EXCEPTIONS_ENABLED ON CACHE BOOL "" FORCE)
	set(USE_ASSERTS OFF CACHE BOOL "" FORCE)
	set(DOUBLE_PRECISION OFF CACHE BOOL "" FORCE)
	set(PHYSICS_REPO_ROOT "${JOLT_SRC}")
	include("${JOLT_SRC}/Jolt/Jolt.cmake")
	set(CMAKE_CXX_STANDARD 20)
	set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

add_library(${PACK_NAME} STATIC
	src/rigJolt.cpp
	src/rigJolt.h
	src/JoltBackend.cpp
	src/JoltBackend.h
)
target_link_libraries(${PACK_NAME} PUBLIC rigkit rigPhysics PRIVATE Jolt)
target_include_directories(${PACK_NAME} PUBLIC
	$<BUILD_INTERFACE:${CMAKE_CURRENT_LIST_DIR}/src>
)
message(STATUS "Configured pack: ${PACK_NAME} (Jolt leaf)")
