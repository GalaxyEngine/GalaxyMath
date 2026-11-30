#pragma once
#include <functional>

#include "Quat.h"

namespace GALAXY::Math::Detail
{
	template<typename T>
	inline void HashCombine(size_t& seed, const T& v)
	{
		seed ^= std::hash<T>{}(v) + 0x9e3779b9 + (seed << 6) + (seed >> 2);
	}
}

template<typename T>
struct std::hash<GALAXY::Math::Vec2<T>>
{
	size_t operator()(const GALAXY::Math::Vec2<T>& v) const noexcept
	{
		size_t seed = 0;
		GALAXY::Math::Detail::HashCombine(seed, v.x);
		GALAXY::Math::Detail::HashCombine(seed, v.y);
		return seed;
	}
};

template<typename T>
struct std::hash<GALAXY::Math::Vec3<T>>
{
	size_t operator()(const GALAXY::Math::Vec3<T>& v) const noexcept
	{
		size_t seed = 0;
		GALAXY::Math::Detail::HashCombine(seed, v.x);
		GALAXY::Math::Detail::HashCombine(seed, v.y);
		GALAXY::Math::Detail::HashCombine(seed, v.z);
		return seed;
	}
};

template<typename T>
struct std::hash<GALAXY::Math::Vec4<T>>
{
	size_t operator()(const GALAXY::Math::Vec4<T>& v) const noexcept
	{
		size_t seed = 0;
		GALAXY::Math::Detail::HashCombine(seed, v.x);
		GALAXY::Math::Detail::HashCombine(seed, v.y);
		GALAXY::Math::Detail::HashCombine(seed, v.z);
		GALAXY::Math::Detail::HashCombine(seed, v.w);
		return seed;
	}
};

template<>
struct std::hash<GALAXY::Math::Quat>
{
	size_t operator()(const GALAXY::Math::Quat& v) const noexcept
	{
		size_t seed = 0;
		GALAXY::Math::Detail::HashCombine(seed, v.x);
		GALAXY::Math::Detail::HashCombine(seed, v.y);
		GALAXY::Math::Detail::HashCombine(seed, v.z);
		GALAXY::Math::Detail::HashCombine(seed, v.w);
		return seed;
	}
};

template<>
struct std::hash<GALAXY::Math::Mat3>
{
	size_t operator()(const GALAXY::Math::Mat3& v) const noexcept
	{
		size_t seed = 0;
		GALAXY::Math::Detail::HashCombine(seed, v.content[0]);
		GALAXY::Math::Detail::HashCombine(seed, v.content[1]);
		GALAXY::Math::Detail::HashCombine(seed, v.content[2]);
		return seed;
	}
};

template<>
struct std::hash<GALAXY::Math::Mat4>
{
	size_t operator()(const GALAXY::Math::Mat4& v) const noexcept
	{
		size_t seed = 0;
		GALAXY::Math::Detail::HashCombine(seed, v.content[0]);
		GALAXY::Math::Detail::HashCombine(seed, v.content[1]);
		GALAXY::Math::Detail::HashCombine(seed, v.content[2]);
		GALAXY::Math::Detail::HashCombine(seed, v.content[3]);
		return seed;
	}
};
