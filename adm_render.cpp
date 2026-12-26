/*
 *  Rendering of ADM sound for two loudspeakers: see adm_render.h.
 *
 *  libadm reads the description, libear computes the gains of each object,
 *  loudspeaker channel and sound field, as ITU-R BS.2127 says; both are of the
 *  European Broadcasting Union. This file reads the WAV container, chooses what
 *  to render, applies the gains over time, and does what libear leaves out:
 *  positions in a room (cartesian), divergence and locking to a loudspeaker.
 *
 *  This file is part of the Bevara filters, LGPL-2.1-or-later.
 */

#include "adm_render.h"

#include <adm/adm.hpp>
#include <adm/common_definitions.hpp>
#include <adm/document.hpp>
#include <adm/elements.hpp>
#include <adm/elements/audio_pack_format_hoa.hpp>
#include <adm/parse.hpp>
#include <ear/ear.hpp>
#include <ear/dsp/block_convolver.hpp>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <functional>
#include <limits>
#include <memory>
#include <set>
#include <sstream>
#include <string>
#include <vector>

namespace {

const double PI = 3.14159265358979323846;
const double FOREVER = std::numeric_limits<double>::infinity();
enum { BLOCK = 512, MAX_ITEMS = 4096, MAX_VISITS = 100000, MAX_BLOCKS = 3000000, MAX_DEPTH = 100 };

/* gains of a channel: direct sound left and right, then diffuse sound */
struct Gains
{
	float g[4] = {0, 0, 0, 0};
};

/* what a block of the description says, from start to end, in samples; the gains
 * move from those of the block before until target */
struct Block
{
	double start = 0, end = FOREVER, target = 0;
	int64_t first = 0, last = 0;
	std::function<Gains()> compute;
	bool ready = false, follows = false;
	Gains gains;

	const Gains &get()
	{
		if (!ready)
		{
			gains = compute();
			for (float &g : gains.g)
				if (!std::isfinite(g))
					g = 0;
			compute = nullptr;
			ready = true;
		}
		return gains;
	}
};

struct Item
{
	int track = -1; /* in the file, from 0 */
	std::vector<Block> blocks;
	size_t at = 0;
};

/* ---- two loudspeakers in a room: the cartesian positions of BS.2127 ---- */

const int STEPS = 40;

double scaled_size(double v)
{
	static const double from[] = {0, 0.2, 0.5, 0.75, 1}, to[] = {0, 0.3, 1, 1.8, 2.8};
	v = std::min(std::max(v, 0.0), 1.0);
	for (int i = 1; i < 5; i++)
		if (v <= from[i])
			return to[i - 1] + (to[i] - to[i - 1]) * (v - from[i - 1]) / (from[i] - from[i - 1]);
	return to[4];
}

void balance(double x, double g[2])
{
	const double a = (std::min(std::max(x, -1.0), 1.0) + 1) * PI / 4;
	g[0] = x >= 1 ? 0 : std::cos(a);
	g[1] = x <= -1 ? 0 : std::sin(a);
}

void unit(double g[2])
{
	const double n = std::sqrt(g[0] * g[0] + g[1] * g[1]);
	g[0] = n > 1e-16 ? g[0] / n : 0;
	g[1] = n > 1e-16 ? g[1] / n : 0;
}

/* An object of some size, between a loudspeaker at x = -1 and another at x = 1:
 * the sizes across only weigh on how much of the object reaches the walls. */
void room_pan(double x, double y, double z, double size_x, double size_y, double size_z, double g[2])
{
	const double limit = 6.5; /* -130 dB */
	const double step = 2.0 / (STEPS - 1);
	const double sx = std::max(scaled_size(size_x), step), sy = std::max(scaled_size(size_y), step);
	const int heights = STEPS / 2;
	const double sz = std::max(scaled_size(size_z), 2.0 / (heights - 1));
	const double p = sx <= 0.5 ? 6.0 : 6.0 - 4.0 * ((sx - 0.5) / (2.8 - 0.5));
	double point[2], fx[2] = {0, 0}, fy = 0, fz = 0, near_wall[2], far_wall[2];
	double front = 0, back = 0, floor = 0, ceiling = 0, inside[2], size[2];

	balance(x, point);
	z = std::max(z, 0.0);
	auto weight = [&](double at, double centre, double s) {
		const double d = 1.5 * (at - centre) / s;
		return std::pow(10.0, -std::min(d * d * d * d, limit));
	};
	for (int i = 0; i < STEPS; i++)
	{
		const double at = i == STEPS - 1 ? 1.0 : -1 + i * step;
		const double wx = weight(at, x, 2 * sx), wy = std::pow(weight(at, y, 2 * sy), p);
		double there[2];
		balance(at, there);
		for (int c = 0; c < 2; c++)
		{
			const double v = std::pow(there[c] * wx, p);
			fx[c] += v;
			if (!i)
				near_wall[c] = v;
			far_wall[c] = v;
		}
		fy += wy;
		if (!i)
			front = wy;
		back = wy;
	}
	for (int i = 0; i < heights; i++)
	{
		const double at = i == heights - 1 ? 1.0 : (double)i / (heights - 1);
		const double wz = std::pow(weight(at, z, sz) * std::cos(at * PI * 3 / 7), p);
		fz += wz;
		if (!i)
			floor = wz;
		ceiling = wz;
	}
	const double least = std::pow(10.0, -limit);
	for (double *f : {&fx[0], &fx[1], &fy, &fz})
		if (*f < least)
			*f = 0;

	const double wall = std::min(x + 1, 1 - x);
	double mu;
	if (wall >= 2 * sx && wall >= 0.4)
	{
		const double n = std::max(2 * sx, 0.4);
		mu = n * n * n / (0.16 * 2 * sx);
	}
	else
		mu = wall / 2 * (wall / 0.4) * (wall / 0.4);

	for (int c = 0; c < 2; c++)
		inside[c] = fx[c] * fy * fz;
	unit(inside);
	for (int c = 0; c < 2; c++)
	{
		const double bound = (near_wall[c] + far_wall[c]) * fy * fz + fx[c] * (front + back) * fz + fx[c] * fy * (floor + ceiling);
		size[c] = std::pow(std::max(bound + mu * inside[c], 0.0), 1 / p);
	}
	unit(size);
	const double fade = 0.2, alpha = sx < fade ? std::cos(sx * PI / (fade * 2)) : 0, beta = sx < fade ? std::sin(sx * PI / (fade * 2)) : 1;
	for (int c = 0; c < 2; c++)
		g[c] = alpha * point[c] + beta * size[c];
	unit(g);
}

/* ---- polar positions, as vectors: x to the right, y ahead, z up ---- */

struct Vec
{
	double x, y, z;
};

Vec to_vec(double azimuth, double elevation, double distance)
{
	const double a = -azimuth * PI / 180, e = elevation * PI / 180;
	return {std::sin(a) * std::cos(e) * distance, std::cos(a) * std::cos(e) * distance, std::sin(e) * distance};
}

ear::PolarPosition to_polar(const Vec &v)
{
	const double flat = std::hypot(v.x, v.y);
	return ear::PolarPosition(-std::atan2(v.x, v.y) * 180 / PI, std::atan2(v.z, flat) * 180 / PI, std::sqrt(flat * flat + v.z * v.z));
}

/* the turn that brings "ahead" to an azimuth and an elevation */
Vec turned(const Vec &v, double azimuth, double elevation)
{
	const Vec right = to_vec(azimuth - 90, 0, 1), ahead = to_vec(azimuth, elevation, 1), up = to_vec(azimuth, elevation + 90, 1);
	return {v.x * right.x + v.y * ahead.x + v.z * up.x, v.x * right.y + v.y * ahead.y + v.z * up.y, v.x * right.z + v.y * ahead.z + v.z * up.z};
}

double between(const Vec &a, const Vec &b)
{
	return std::sqrt((a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y) + (a.z - b.z) * (a.z - b.z));
}

/* The loudspeaker that a position is locked to: when both are as near, that of
 * the right, which the recommendation names first. */
Vec locked(const Vec &position, const Vec &left, const Vec &right, double most)
{
	const double tolerance = 1e-5, l = between(position, left), r = between(position, right);
	const bool can_l = l < most + tolerance, can_r = r < most + tolerance;
	if (!can_l && !can_r)
		return position;
	return can_r && (!can_l || r < l + tolerance) ? right : left;
}

/* ---- the renderer ---- */

struct Panners
{
	ear::Layout layout = ear::getLayout("0+2+0");
	ear::GainCalculatorObjects objects{layout};
	ear::GainCalculatorDirectSpeakers speakers{layout};
	ear::GainCalculatorHOA fields{layout};
	std::vector<double> direct = std::vector<double>(2), diffuse = std::vector<double>(2);
};

/* A position held at an edge of the screen: that of the recommendation, 58
 * degrees wide and 1.78 times wider than high. (Not done in a room.) */
template <typename T>
void to_screen_edge(const T &from, double &azimuth, double &elevation)
{
	if (!from.template has<adm::ScreenEdgeLock>())
		return;
	const adm::ScreenEdgeLock lock = from.template get<adm::ScreenEdgeLock>();
	const double side = 29, top = std::atan(std::tan(side * PI / 180) / 1.78) * 180 / PI;
	if (lock.has<adm::HorizontalEdge>())
		azimuth = lock.get<adm::HorizontalEdge>().get() == "left" ? side : -side;
	if (lock.has<adm::VerticalEdge>())
		elevation = lock.get<adm::VerticalEdge>().get() == "top" ? top : -top;
}

void no_warning(const ear::Warning &) {}

double seconds(const adm::Time &t)
{
	if (t.isFractional())
	{
		const adm::FractionalTime f = t.asFractional();
		return (double)f.numerator() / (double)f.denominator();
	}
	return (double)t.asNanoseconds().count() * 1e-9;
}

/* The parser calls itself for each element inside another. */
bool too_deep(const std::string &xml)
{
	int deep = 0;
	for (size_t i = xml.find('<'); i != std::string::npos; i = xml.find('<', i + 1))
	{
		const char next = i + 1 < xml.size() ? xml[i + 1] : 0;
		if (next == '/')
			deep--;
		else if (next != '!' && next != '?')
		{
			const size_t end = xml.find('>', i);
			if (end == std::string::npos)
				return false;
			if (xml[end - 1] != '/' && ++deep > MAX_DEPTH)
				return true;
		}
	}
	return false;
}

int64_t sample_after(double at)
{
	return at >= 9e15 ? (int64_t)9e15 : (int64_t)std::ceil(at - 1e-5);
}

}

struct AdmFile
{
	const uint8_t *samples = nullptr;
	uint32_t bits = 0, is_float = 0, law = 0, channels = 0, rate = 0, frame = 0;
	uint64_t frames = 0, at = 0;
	AdmInfo info = {};

	std::shared_ptr<adm::Document> document;
	std::unique_ptr<Panners> panners;
	std::vector<Item> items;
	bool plain = false; /* one or two channels, given back as they are */

	/* diffuse sound goes through one filter for each loudspeaker, that delays it:
	 * the direct sound waits for it */
	bool diffuse = false;
	std::unique_ptr<ear::dsp::block_convolver::BlockConvolver> filters[2];
	std::vector<float> waiting[2];
	int delay = 0;
	int64_t clock = 0;      /* first sample of the next block */
	std::vector<float> made; /* a block, interleaved */
	size_t made_at = 0;
	float level = 1;

	int visits = 0, nb_blocks = 0;

	/* ---- the container ---- */

	struct Chna
	{
		int track;
		std::string uid, track_format, pack_format;
	};
	std::vector<Chna> chna;
	std::string axml;
	uint32_t mask = 0;

	static uint32_t u16(const uint8_t *d) { return d[0] | d[1] << 8; }
	static uint32_t u32(const uint8_t *d) { return d[0] | d[1] << 8 | d[2] << 16 | (uint32_t)d[3] << 24; }
	static uint64_t u64(const uint8_t *d) { return u32(d) | (uint64_t)u32(d + 4) << 32; }

	static std::string text(const uint8_t *d, size_t n)
	{
		std::string s((const char *)d, n);
		s.resize(std::min(s.find('\0'), n));
		while (!s.empty() && s.back() == ' ')
			s.pop_back();
		return s;
	}

	int read_container(const uint8_t *d, size_t size)
	{
		uint64_t long_data = 0, data_size = 0;
		std::vector<std::pair<uint32_t, uint64_t>> long_chunks;
		size_t at = 12;
		int tag = -1;
		if (size < 20 || memcmp(d + 8, "WAVE", 4) || (memcmp(d, "RIFF", 4) && memcmp(d, "RF64", 4) && memcmp(d, "BW64", 4)))
			return ADM_ERR_FORMAT;
		while (at + 8 <= size)
		{
			const uint8_t *c = d + at;
			const uint8_t *body = c + 8;
			const uint64_t left = size - at - 8;
			uint64_t n = u32(c + 4);
			if (n == 0xffffffffu)
			{
				if (!memcmp(c, "data", 4) && long_data)
					n = long_data;
				for (auto &l : long_chunks)
					if (l.first == u32(c))
						n = l.second;
			}
			const uint64_t whole = n;
			n = std::min(n, left);
			if (!memcmp(c, "ds64", 4) && n >= 28)
			{
				const uint32_t count = u32(body + 24);
				long_data = u64(body + 8);
				for (uint32_t i = 0; i < count && 28 + 12 * (uint64_t)(i + 1) <= n; i++)
					long_chunks.push_back({u32(body + 28 + 12 * i), u64(body + 32 + 12 * i)});
			}
			else if (!memcmp(c, "fmt ", 4) && n >= 16)
			{
				tag = (int)u16(body);
				channels = u16(body + 2);
				rate = u32(body + 4);
				frame = u16(body + 12);
				bits = u16(body + 14);
				if (tag == 0xfffe && n >= 40)
				{
					mask = u32(body + 20);
					tag = (int)u16(body + 24);
				}
			}
			else if (!memcmp(c, "data", 4) && !samples)
			{
				samples = body;
				data_size = n;
			}
			else if (!memcmp(c, "axml", 4) && axml.empty())
				axml.assign((const char *)body, n);
			else if (!memcmp(c, "chna", 4) && n >= 4 && chna.empty())
				for (uint64_t i = 4; i + 40 <= n; i += 40)
				{
					const int track = (int)u16(body + i);
					if (track)
						chna.push_back({track, text(body + i + 2, 12), text(body + i + 14, 14), text(body + i + 28, 11)});
				}
			if (whole + (whole & 1) > left)
				break;
			at += 8 + whole + (whole & 1);
		}
		if (tag < 0 || !samples)
			return ADM_ERR_FORMAT;
		is_float = tag == 3;
		law = tag == 6 || tag == 7 ? (uint32_t)tag : 0;
		if (law ? bits != 8 : is_float ? bits != 32 && bits != 64 : tag != 1 || (bits != 8 && bits != 16 && bits != 24 && bits != 32))
			return ADM_ERR_CODEC;
		if (!channels || channels > 1024 || rate < 1000 || rate > 768000 || frame != channels * bits / 8)
			return ADM_ERR_FORMAT;
		frames = data_size / frame;
		return 0;
	}

	/* G.711: a sign, three bits of exponent, four of mantissa */
	int companded(uint8_t v) const
	{
		v ^= law == 6 ? 0x55 : 0xff;
		const int e = v >> 4 & 7, m = v & 15;
		const int a = law == 6 ? (e ? (2 * m + 33) << (e + 2) : (2 * m + 1) << 3) : ((2 * m + 33) << (e + 2)) - 132;
		return ((v & 0x80) != 0) == (law == 6) ? a : -a;
	}

	float sample(uint64_t f, uint32_t c) const
	{
		const uint8_t *d = samples + f * frame + c * (bits / 8);
		if (is_float)
		{
			float v;
			if (bits == 64)
			{
				double w;
				memcpy(&w, d, 8);
				v = (float)w;
			}
			else
				memcpy(&v, d, 4);
			return std::isfinite(v) ? v : 0;
		}
		if (bits == 8)
			return (law ? (float)companded(d[0]) : ((float)d[0] - 128) * 256) / 32768.0f;
		if (bits == 16)
			return (float)(int16_t)u16(d) / 32768.0f;
		if (bits == 24)
			return (float)((int32_t)((uint32_t)d[0] << 8 | (uint32_t)d[1] << 16 | (uint32_t)d[2] << 24) >> 8) / 8388608.0f;
		return (float)(int32_t)u32(d) / 2147483648.0f;
	}

	/* ---- the gains of the blocks ---- */

	Gains object_gains(const adm::AudioBlockFormatObjects *b, double gain, const adm::AudioObject *object)
	{
		Gains r;
		double g[2] = {0, 0};
		double divergence = 0, range = -1, position_range = 0;
		const double width = b->get<adm::Width>().get(), height = b->get<adm::Height>().get(), depth = b->get<adm::Depth>().get();
		const double diffuse_part = std::min(std::max((double)b->get<adm::Diffuse>().get(), 0.0), 1.0);
		bool lock = false;
		double lock_most = FOREVER;

		if (b->has<adm::ObjectDivergence>())
		{
			const adm::ObjectDivergence v = b->get<adm::ObjectDivergence>();
			divergence = std::min(std::max((double)v.get<adm::Divergence>().get(), 0.0), 1.0);
			if (v.has<adm::AzimuthRange>())
				range = v.get<adm::AzimuthRange>().get();
			if (v.has<adm::PositionRange>())
				position_range = v.get<adm::PositionRange>().get();
		}
		if (b->has<adm::ChannelLock>())
		{
			const adm::ChannelLock v = b->get<adm::ChannelLock>();
			lock = v.get<adm::ChannelLockFlag>().get();
			if (v.has<adm::MaxDistance>())
				lock_most = v.get<adm::MaxDistance>().get();
		}
		const double part[3] = {(1 - divergence) / (divergence + 1), divergence / (divergence + 1), divergence / (divergence + 1)};
		const int count = divergence > 0 ? 3 : 1;

		if (b->has<adm::CartesianPosition>())
		{
			const adm::CartesianPosition c = b->get<adm::CartesianPosition>();
			Vec v = {c.get<adm::X>().get(), c.get<adm::Y>().get(), c.has<adm::Z>() ? c.get<adm::Z>().get() : 0.0f};
			if (object && object->has<adm::CartesianPositionOffset>())
			{
				const adm::CartesianPositionOffset o = object->get<adm::CartesianPositionOffset>();
				v = {v.x + o.get<adm::XOffset>().get(), v.y + o.get<adm::YOffset>().get(), v.z + o.get<adm::ZOffset>().get()};
			}
			if (lock)
				v = locked(v, {-1, 1, 0}, {1, 1, 0}, lock_most);
			for (int i = 0; i < count; i++)
			{
				double one[2], x = v.x + (i == 1 ? position_range : i == 2 ? -position_range : 0);
				if (count > 1)
					x = std::min(std::max(x, -1.0), 1.0);
				/* (the reference renderer takes them in this order) */
				if (width > 0 || height > 0 || depth > 0)
					room_pan(x, v.y, v.z, width, height, depth, one);
				else
					balance(x, one);
				g[0] += part[i] * one[0] * one[0];
				g[1] += part[i] * one[1] * one[1];
			}
		}
		else
		{
			const adm::SphericalPosition s = b->get<adm::SphericalPosition>();
			double azimuth = s.get<adm::Azimuth>().get(), elevation = s.get<adm::Elevation>().get();
			double distance = s.has<adm::Distance>() ? s.get<adm::Distance>().get() : 1.0;
			if (object && object->has<adm::SphericalPositionOffset>())
			{
				const adm::SphericalPositionOffset o = object->get<adm::SphericalPositionOffset>();
				azimuth += o.get<adm::AzimuthOffset>().get();
				elevation = std::min(std::max(elevation + o.get<adm::ElevationOffset>().get(), -90.0), 90.0);
				distance = std::max(distance + o.get<adm::DistanceOffset>().get(), 0.0);
			}
			to_screen_edge(s, azimuth, elevation);
			if (lock)
			{
				const ear::PolarPosition p = to_polar(locked(to_vec(azimuth, elevation, distance), to_vec(30, 0, 1), to_vec(-30, 0, 1), lock_most));
				azimuth = p.azimuth;
				elevation = p.elevation;
				distance = p.distance;
			}
			if (range < 0)
				range = 45;
			for (int i = 0; i < count; i++)
			{
				ear::ObjectsTypeMetadata m;
				ear::PolarPosition p(azimuth, elevation, distance);
				if (i)
					p = to_polar(turned(to_vec(i == 1 ? range : -range, 0, distance), azimuth, elevation));
				m.position = p;
				m.width = width;
				m.height = height;
				m.depth = depth;
				panners->objects.calculate(m, panners->direct, panners->diffuse, no_warning);
				for (int c = 0; c < 2; c++)
					g[c] += part[i] * panners->direct[c] * panners->direct[c];
			}
		}
		gain *= b->get<adm::Gain>().asLinear();
		for (int c = 0; c < 2; c++)
		{
			const double v = std::sqrt(g[c]) * gain;
			r.g[c] = (float)(v * std::sqrt(1 - diffuse_part));
			r.g[2 + c] = (float)(v * std::sqrt(diffuse_part));
		}
		return r;
	}

	static std::string bare_label(std::string label)
	{
		const size_t colon = label.rfind(':');
		if (!label.compare(0, 4, "urn:") && colon != std::string::npos)
			label.erase(0, colon + 1);
		return label;
	}

	Gains speaker_gains(const adm::AudioBlockFormatDirectSpeakers *b, double gain, const ear::ChannelFrequency &frequency, const std::string &pack)
	{
		Gains r;
		std::vector<std::string> labels;
		const adm::SpeakerLabels given = b->get<adm::SpeakerLabels>();
		for (const adm::SpeakerLabel &l : given)
			labels.push_back(l.get());
		gain *= b->get<adm::Gain>().asLinear();

		if (b->has<adm::CartesianSpeakerPosition>())
		{
			const adm::CartesianSpeakerPosition c = b->get<adm::CartesianSpeakerPosition>();
			double g[2];
			/* two loudspeakers have no use for the low frequency effects */
			if (frequency.lowPass && *frequency.lowPass <= 200 && !frequency.highPass)
				return r;
			for (const std::string &l : labels)
				if (l.find("LFE") != std::string::npos)
					return r;
			balance(c.get<adm::X>().get(), g);
			const std::string label = labels.empty() ? "" : bare_label(labels[0]);
			if (label == "M+030" || label == "M-030")
			{
				g[0] = label == "M+030";
				g[1] = label == "M-030";
			}
			r.g[0] = (float)(g[0] * gain);
			r.g[1] = (float)(g[1] * gain);
			return r;
		}

		const adm::SphericalSpeakerPosition s = b->get<adm::SphericalSpeakerPosition>();
		double azimuth = s.get<adm::Azimuth>().get(), elevation = s.get<adm::Elevation>().get();
		to_screen_edge(s, azimuth, elevation);
		ear::PolarSpeakerPosition p(azimuth, elevation, s.has<adm::Distance>() ? s.get<adm::Distance>().get() : 1.0);
		if (s.has<adm::AzimuthMin>())
			p.azimuthMin = s.get<adm::AzimuthMin>().get();
		if (s.has<adm::AzimuthMax>())
			p.azimuthMax = s.get<adm::AzimuthMax>().get();
		if (s.has<adm::ElevationMin>())
			p.elevationMin = s.get<adm::ElevationMin>().get();
		if (s.has<adm::ElevationMax>())
			p.elevationMax = s.get<adm::ElevationMax>().get();
		if (s.has<adm::DistanceMin>())
			p.distanceMin = s.get<adm::DistanceMin>().get();
		if (s.has<adm::DistanceMax>())
			p.distanceMax = s.get<adm::DistanceMax>().get();
		return speaker_gains(labels, p, gain, frequency, pack);
	}

	Gains speaker_gains(const std::vector<std::string> &labels, const ear::PolarSpeakerPosition &p, double gain, const ear::ChannelFrequency &frequency, const std::string &pack)
	{
		Gains r;
		ear::DirectSpeakersTypeMetadata m;
		m.speakerLabels = labels;
		m.position = p;
		m.channelFrequency = frequency;
		if (!pack.empty())
			m.audioPackFormatID = pack;
		panners->speakers.calculate(m, panners->direct, no_warning);
		r.g[0] = (float)(panners->direct[0] * gain);
		r.g[1] = (float)(panners->direct[1] * gain);
		return r;
	}

	/* ---- what to render ---- */

	struct Source
	{
		std::shared_ptr<adm::AudioObject> object;
		std::shared_ptr<adm::AudioTrackUid> uid;
		std::shared_ptr<adm::AudioChannelFormat> channel;
		std::shared_ptr<adm::AudioPackFormat> pack;
		double gain;
		int track;
	};

	int track_of(const std::shared_ptr<adm::AudioTrackUid> &uid) const
	{
		const std::string id = adm::formatId(uid->get<adm::AudioTrackUidId>());
		for (const Chna &c : chna)
			if (c.uid.size() == id.size() && std::equal(id.begin(), id.end(), c.uid.begin(), [](char a, char b) { return (a | 32) == (b | 32); }))
				return c.track - 1;
		return -1;
	}

	static std::shared_ptr<adm::AudioChannelFormat> channel_of(const std::shared_ptr<adm::AudioTrackUid> &uid)
	{
		std::shared_ptr<adm::AudioChannelFormat> direct = uid->getReference<adm::AudioChannelFormat>();
		if (direct)
			return direct;
		const std::shared_ptr<adm::AudioTrackFormat> track = uid->getReference<adm::AudioTrackFormat>();
		const std::shared_ptr<adm::AudioStreamFormat> stream = track ? track->getReference<adm::AudioStreamFormat>() : nullptr;
		return stream ? stream->getReference<adm::AudioChannelFormat>() : nullptr;
	}

	/* The table of tracks completes the description, or stands for it. */
	void apply_chna()
	{
		std::set<std::string> known;
		for (auto uid : document->getElements<adm::AudioTrackUid>())
			known.insert(adm::formatId(uid->get<adm::AudioTrackUidId>()));
		for (const Chna &c : chna)
		{
			std::shared_ptr<adm::AudioTrackUid> uid;
			try
			{
				const adm::AudioTrackUidId id = adm::parseAudioTrackUidId(c.uid);
				uid = document->lookup(id);
				if (!uid)
				{
					uid = adm::AudioTrackUid::create(id);
					document->add(uid);
				}
				if (!uid->getReference<adm::AudioTrackFormat>() && !uid->getReference<adm::AudioChannelFormat>())
				{
					if (!c.track_format.compare(0, 3, "AC_"))
					{
						/* the newer files name the channel: "AC_00010001_00" */
						auto f = document->lookup(adm::parseAudioChannelFormatId(c.track_format.substr(0, 11)));
						if (f)
							uid->setReference(f);
					}
					else
					{
						auto f = document->lookup(adm::parseAudioTrackFormatId(c.track_format));
						if (f)
							uid->setReference(f);
					}
				}
				if (!uid->getReference<adm::AudioPackFormat>() && !c.pack_format.empty())
				{
					auto f = document->lookup(adm::parseAudioPackFormatId(c.pack_format));
					if (f)
						uid->setReference(f);
				}
			}
			catch (const std::exception &)
			{
				/* a line that names nothing */
			}
		}
	}

	void channels_in(const std::shared_ptr<adm::AudioPackFormat> &pack, std::vector<std::shared_ptr<adm::AudioChannelFormat>> &to, int deep)
	{
		if (deep > 8 || ++visits > MAX_VISITS)
			return;
		for (auto c : pack->getReferences<adm::AudioChannelFormat>())
			to.push_back(c);
		for (auto p : pack->getReferences<adm::AudioPackFormat>())
			channels_in(p, to, deep + 1);
	}

	/* The blocks of a channel, in samples. */
	template <typename B, typename Make>
	void add_blocks(Item &item, const std::shared_ptr<adm::AudioChannelFormat> &channel, const std::shared_ptr<adm::AudioObject> &object, Make make)
	{
		const double from = object ? seconds(object->get<adm::Start>().get()) * rate : 0;
		const double until = object && object->has<adm::Duration>() ? from + seconds(object->get<adm::Duration>().get()) * rate : FOREVER;
		for (const B &b : channel->getElements<B>())
		{
			if (++nb_blocks > MAX_BLOCKS)
				throw std::runtime_error("too many blocks");
			Block k;
			k.start = from + (b.template has<adm::Rtime>() ? seconds(b.template get<adm::Rtime>().get()) * rate : 0);
			k.end = b.template has<adm::Duration>() ? k.start + seconds(b.template get<adm::Duration>().get()) * rate : until;
			k.target = k.start;
			k.compute = make(&b, k);
			if (!item.blocks.empty())
			{
				/* a block without duration lasts until the next one */
				Block &before = item.blocks.back();
				if (before.end == until || before.end > k.start)
					before.end = std::max(k.start, before.start);
				k.follows = std::fabs(before.end - k.start) < 1e-3;
			}
			item.blocks.push_back(std::move(k));
		}
		for (Block &k : item.blocks)
		{
			k.end = std::max(std::min(k.end, until), k.start);
			k.target = k.follows ? std::min(k.target, k.end) : k.start;
			k.first = std::max<int64_t>(sample_after(k.start), 0);
			k.last = std::max(sample_after(k.end), k.first);
		}
	}

	void add_item(Item &&item)
	{
		if (!item.blocks.empty() && items.size() < MAX_ITEMS)
			items.push_back(std::move(item));
	}

	void add_field(const std::vector<std::shared_ptr<adm::AudioChannelFormat>> &channels, const std::vector<int> &tracks, const std::shared_ptr<adm::AudioPackFormat> &pack, const Source &s)
	{
		ear::HOATypeMetadata m;
		std::vector<const adm::AudioBlockFormatHoa *> blocks;
		const auto hoa = std::dynamic_pointer_cast<adm::AudioPackFormatHoa>(pack);
		for (auto &c : channels)
		{
			auto range = c->getElements<adm::AudioBlockFormatHoa>();
			if (range.begin() == range.end())
				return;
			const adm::AudioBlockFormatHoa &b = *range.begin();
			if (!b.has<adm::Order>() || !b.has<adm::Degree>())
				return;
			blocks.push_back(&b);
			m.orders.push_back(b.get<adm::Order>().get());
			m.degrees.push_back(b.get<adm::Degree>().get());
			if (m.orders.back() > 12)
				return;
		}
		if (blocks.empty())
			return;
		m.normalization = blocks[0]->isDefault<adm::Normalization>() && hoa ? hoa->get<adm::Normalization>().get() : blocks[0]->get<adm::Normalization>().get();
		m.nfcRefDist = 0;
		std::vector<std::vector<double>> gains(channels.size(), std::vector<double>(2));
		panners->fields.calculate(m, gains, no_warning);
		info.fields++;
		for (size_t i = 0; i < channels.size(); i++)
		{
			if (tracks[i] < 0)
				continue;
			Item item;
			item.track = tracks[i];
			const double gain = s.gain * blocks[i]->get<adm::Gain>().asLinear();
			Gains r;
			r.g[0] = (float)(gains[i][0] * gain);
			r.g[1] = (float)(gains[i][1] * gain);
			add_blocks<adm::AudioBlockFormatHoa>(item, channels[i], s.object, [r](const adm::AudioBlockFormatHoa *, Block &) { return [r]() { return r; }; });
			add_item(std::move(item));
		}
	}

	void add_sources(const std::vector<Source> &sources)
	{
		std::set<const adm::AudioTrackUid *> done;
		for (const Source &s : sources)
		{
			const adm::TypeDescriptor type = s.channel->get<adm::TypeDescriptor>();
			const std::string channel_name = s.channel->get<adm::AudioChannelFormatName>().get();
			if (done.count(s.uid.get()))
				continue;
			if (type == adm::TypeDefinition::OBJECTS)
			{
				Item item;
				item.track = s.track;
				add_blocks<adm::AudioBlockFormatObjects>(item, s.channel, s.object, [&](const adm::AudioBlockFormatObjects *b, Block &k) {
					const adm::AudioObject *object = s.object.get();
					const double gain = s.gain;
					if (b->get<adm::Diffuse>().get() > 0)
						diffuse = true;
					const adm::JumpPosition jump = b->get<adm::JumpPosition>();
					if (!jump.get<adm::JumpPositionFlag>().get())
						k.target = k.end;
					else if (jump.has<adm::InterpolationLength>())
						k.target = k.start + (double)std::chrono::duration_cast<std::chrono::nanoseconds>(jump.get<adm::InterpolationLength>().get()).count() * 1e-9 * rate;
					return [this, b, gain, object]() { return object_gains(b, gain, object); };
				});
				info.objects += !item.blocks.empty();
				add_item(std::move(item));
			}
			else if (type == adm::TypeDefinition::DIRECT_SPEAKERS)
			{
				Item item;
				ear::ChannelFrequency frequency;
				item.track = s.track;
				if (s.channel->has<adm::Frequency>())
				{
					const adm::Frequency f = s.channel->get<adm::Frequency>();
					if (f.has<adm::LowPass>())
						frequency.lowPass = f.get<adm::LowPass>().get();
					if (f.has<adm::HighPass>())
						frequency.highPass = f.get<adm::HighPass>().get();
				}
				const std::string pack = s.pack ? adm::formatId(s.pack->get<adm::AudioPackFormatId>()) : "";
				add_blocks<adm::AudioBlockFormatDirectSpeakers>(item, s.channel, s.object, [&](const adm::AudioBlockFormatDirectSpeakers *b, Block &) {
					const double gain = s.gain;
					return [this, b, gain, frequency, pack]() { return speaker_gains(b, gain, frequency, pack); };
				});
				info.speakers += !item.blocks.empty();
				add_item(std::move(item));
			}
			else if (type == adm::TypeDefinition::HOA)
			{
				/* all the channels of the field together, those without a track silent */
				std::shared_ptr<adm::AudioPackFormat> pack = s.pack;
				if (s.object)
					for (auto p : s.object->getReferences<adm::AudioPackFormat>())
					{
						std::vector<std::shared_ptr<adm::AudioChannelFormat>> in;
						channels_in(p, in, 0);
						if (std::find(in.begin(), in.end(), s.channel) != in.end())
						{
							pack = p;
							break;
						}
					}
				if (!pack)
				{
					info.ignored++;
					continue;
				}
				std::vector<std::shared_ptr<adm::AudioChannelFormat>> channels;
				channels_in(pack, channels, 0);
				if (channels.size() > 256)
					channels.resize(256);
				std::vector<int> tracks(channels.size(), -1);
				bool any = false;
				for (size_t i = 0; i < channels.size(); i++)
					for (const Source &t : sources)
						if (t.object == s.object && t.channel == channels[i] && !done.count(t.uid.get()))
						{
							tracks[i] = t.track;
							done.insert(t.uid.get());
							any = true;
							break;
						}
				if (any)
					add_field(channels, tracks, pack, s);
				else
					info.ignored++;
			}
			else if (type == adm::TypeDefinition::BINAURAL)
			{
				/* made for headphones: the left ear to the left */
				const bool right = channel_name.find("ight") != std::string::npos;
				Gains r;
				Item item;
				r.g[right] = (float)s.gain;
				item.track = s.track;
				add_blocks<adm::AudioBlockFormatBinaural>(item, s.channel, s.object, [r](const adm::AudioBlockFormatBinaural *, Block &) { return [r]() { return r; }; });
				info.speakers += !item.blocks.empty();
				add_item(std::move(item));
			}
			else
				info.ignored++;
		}
	}

	void add_uid(const std::shared_ptr<adm::AudioTrackUid> &uid, const std::shared_ptr<adm::AudioObject> &object, double gain, std::vector<Source> &sources)
	{
		Source s;
		s.object = object;
		s.uid = uid;
		s.gain = gain;
		s.track = track_of(uid);
		s.channel = channel_of(uid);
		s.pack = uid->getReference<adm::AudioPackFormat>();
		if (s.channel && s.track >= 0 && s.track < (int)channels && sources.size() < MAX_ITEMS)
			sources.push_back(s);
	}

	void add_object(const std::shared_ptr<adm::AudioObject> &object, double gain, const std::set<const adm::AudioObject *> &left_out, int deep)
	{
		if (deep > 16 || ++visits > MAX_VISITS || left_out.count(object.get()))
			return;
		std::vector<Source> sources;
		gain *= object->get<adm::Mute>().get() ? 0 : object->get<adm::Gain>().asLinear();
		for (auto uid : object->getReferences<adm::AudioTrackUid>())
			add_uid(uid, object, gain, sources);
		add_sources(sources);
		for (auto o : object->getReferences<adm::AudioObject>())
			add_object(o, gain, left_out, deep + 1);
	}

	void choose()
	{
		std::shared_ptr<adm::AudioProgramme> programme;
		std::set<const adm::AudioObject *> left_out;
		std::string lowest;
		for (auto p : document->getElements<adm::AudioProgramme>())
		{
			const std::string id = adm::formatId(p->get<adm::AudioProgrammeId>());
			if (!programme || id < lowest)
			{
				programme = p;
				lowest = id;
			}
		}
		/* of objects that stand for one another, languages for example, the first */
		auto objects = document->getElements<adm::AudioObject>();
		for (auto o : objects)
			for (auto other : o->getComplementaryObjects())
				left_out.insert(other.get());
		if (programme)
		{
			const std::string name = programme->get<adm::AudioProgrammeName>().get();
			snprintf(info.programme, sizeof(info.programme), "%s", name.c_str());
			for (auto c : programme->getReferences<adm::AudioContent>())
				for (auto o : c->getReferences<adm::AudioObject>())
					add_object(o, 1, left_out, 0);
		}
		else if (objects.begin() != objects.end())
		{
			std::set<const adm::AudioObject *> inner;
			for (auto o : objects)
				for (auto i : o->getReferences<adm::AudioObject>())
					inner.insert(i.get());
			for (auto o : objects)
				if (!inner.count(o.get()))
					add_object(o, 1, left_out, 0);
		}
		else
		{
			std::vector<Source> sources;
			for (auto uid : document->getElements<adm::AudioTrackUid>())
				add_uid(uid, nullptr, 1, sources);
			add_sources(sources);
		}
	}

	/* A file without description: the usual order of its loudspeakers. */
	int guess()
	{
		struct Place
		{
			const char *label;
			float azimuth, elevation;
		};
		static const Place places[18] = {{"M+030", 30, 0}, {"M-030", -30, 0}, {"M+000", 0, 0}, {"LFE1", 45, -30}, {"M+135", 135, 0}, {"M-135", -135, 0}, {"M+030", 15, 0}, {"M-030", -15, 0},
			{"M+180", 180, 0}, {"M+090", 90, 0}, {"M-090", -90, 0}, {"T+000", 0, 90}, {"U+030", 30, 30}, {"U+000", 0, 30}, {"U-030", -30, 30}, {"U+135", 135, 30}, {"U+180", 180, 30}, {"U-135", -135, 30}};
		static const uint32_t usual[9] = {0, 0, 0, 7, 0x33, 0x37, 0x3f, 0x13f, 0x63f};
		uint32_t m = mask, bit = 0;
		plain = channels <= 2;
		if (plain)
			return 0;
		if (!m && channels <= 8)
			m = usual[channels];
		if (__builtin_popcount(m & 0x3ffff) != (int)channels)
			return ADM_ERR_CHANNELS;
		for (uint32_t c = 0; c < channels; c++, bit++)
		{
			while (!(m >> bit & 1))
				bit++;
			Place place = places[bit];
			/* behind, when there is nothing at the sides, is 5.1's surround */
			if ((bit == 4 || bit == 5) && !(m & 0x600))
				place = bit == 4 ? Place{"M+110", 110, 0} : Place{"M-110", -110, 0};
			if (bit == 9 && !(m & 0x30))
				place = {"M+110", 110, 0};
			if (bit == 10 && !(m & 0x30))
				place = {"M-110", -110, 0};
			Item item;
			Block k;
			item.track = (int)c;
			k.last = sample_after(k.end);
			k.gains = speaker_gains({place.label}, ear::PolarSpeakerPosition(place.azimuth, place.elevation, 1), 1, {}, "");
			k.ready = true;
			item.blocks.push_back(k);
			items.push_back(item);
			info.speakers++;
		}
		return 0;
	}

	int open(const uint8_t *data, size_t size)
	{
		int e = read_container(data, size);
		if (e)
			return e;
		info.rate = rate;
		info.channels_in = channels;
		info.samples = frames;
		info.channels = 2;
		panners = std::make_unique<Panners>();
		if (!axml.empty() || !chna.empty())
		{
			try
			{
				if (!axml.empty())
				{
					if (too_deep(axml))
						throw std::runtime_error("not a description");
					std::istringstream in(axml);
					document = adm::parseXml(in, adm::xml::ParserOptions::recursive_node_search);
				}
				else
					document = adm::getCommonDefinitions();
				apply_chna();
				choose();
			}
			catch (const std::exception &error)
			{
				snprintf(info.warning, sizeof(info.warning), "%s", error.what());
				items.clear();
				info.objects = info.speakers = info.fields = 0;
				diffuse = false;
			}
			axml.clear();
			if (items.empty() && channels > 2 && !info.warning[0])
				return ADM_ERR_EMPTY;
		}
		if (items.empty())
		{
			document.reset();
			e = guess();
			if (e)
				return e;
			if (plain)
				info.channels = channels;
		}
		if (diffuse)
		{
			const std::vector<std::vector<float>> design = ear::designDecorrelators<float>(panners->layout);
			ear::dsp::block_convolver::Context context(BLOCK, ear::get_fft_kiss<float>());
			delay = ear::decorrelatorCompensationDelay();
			for (int c = 0; c < 2; c++)
			{
				ear::dsp::block_convolver::Filter filter(context, design[c].size(), design[c].data());
				filters[c] = std::make_unique<ear::dsp::block_convolver::BlockConvolver>(context, filter);
				waiting[c].assign(delay, 0.0f);
			}
		}
		return 0;
	}

	/* ---- the sound ---- */

	void apply(Item &item, float *const bus[4])
	{
		const int64_t end = clock + BLOCK;
		while (item.at < item.blocks.size())
		{
			Block &k = item.blocks[item.at];
			const int64_t from = std::max(k.first, clock), to = std::min(k.last, end);
			if (from < to)
			{
				const Gains now = k.get();
				Gains before = now;
				const int64_t still = std::min(std::max(sample_after(k.target), from), to);
				const bool moves = k.follows && k.target > k.start && from < still;
				if (moves)
					before = item.blocks[item.at - 1].get();
				const double length = k.target - k.start;
				const int64_t known = std::min<int64_t>(to, (int64_t)frames);
				for (int64_t i = from; i < known; i++)
				{
					const float v = sample(i, item.track);
					if (i < still && moves)
					{
						const float p = (float)((i - k.start) / length);
						for (int c = 0; c < (diffuse ? 4 : 2); c++)
							bus[c][i - clock] += v * (before.g[c] * (1 - p) + now.g[c] * p);
					}
					else
						for (int c = 0; c < (diffuse ? 4 : 2); c++)
							bus[c][i - clock] += v * now.g[c];
				}
			}
			if (k.last > end)
				break;
			item.at++;
		}
	}

	void make_block()
	{
		float direct[2][BLOCK], spread[2][BLOCK], filtered[BLOCK];
		float *const bus[4] = {direct[0], direct[1], spread[0], spread[1]};
		memset(direct, 0, sizeof(direct));
		memset(spread, 0, sizeof(spread));
		for (Item &i : items)
			apply(i, bus);
		clock += BLOCK;
		made.resize(BLOCK * 2);
		made_at = 0;
		for (int c = 0; c < 2; c++)
		{
			if (!diffuse)
			{
				for (int i = 0; i < BLOCK; i++)
					made[2 * i + c] = direct[c][i];
				continue;
			}
			filters[c]->process(spread[c], filtered);
			waiting[c].insert(waiting[c].end(), direct[c], direct[c] + BLOCK);
			for (int i = 0; i < BLOCK; i++)
				made[2 * i + c] = waiting[c][i] + filtered[i];
			waiting[c].erase(waiting[c].begin(), waiting[c].begin() + BLOCK);
		}
		if (diffuse && clock == BLOCK)
			made_at = delay; /* what came before the first sample */
	}

	int render(float *to, int count)
	{
		int n = 0;
		if (plain)
		{
			for (; n < count && at < frames; n++, at++)
				for (uint32_t c = 0; c < channels; c++)
					*to++ = sample(at, c);
			return n;
		}
		while (n < count && at < frames)
		{
			if (made_at * 2 >= made.size())
				make_block();
			for (; n < count && at < frames && made_at * 2 < made.size(); n++, at++, made_at++)
			{
				*to++ = made[2 * made_at];
				*to++ = made[2 * made_at + 1];
			}
		}
		return n;
	}
};

template <typename F>
static int guarded(F f)
{
	try
	{
		return f();
	}
	catch (const std::bad_alloc &)
	{
		return ADM_ERR_MEMORY;
	}
	catch (const std::exception &)
	{
		return ADM_ERR_FORMAT;
	}
}

AdmFile *adm_open(const uint8_t *data, size_t size, int *error)
{
	AdmFile *f = nullptr;
	*error = guarded([&]() {
		f = new AdmFile;
		return f->open(data, size);
	});
	if (*error)
	{
		delete f;
		return nullptr;
	}
	return f;
}

void adm_info(const AdmFile *f, AdmInfo *info) { *info = f->info; }
int adm_render_float(AdmFile *f, float *to, int samples)
{
	return guarded([&]() { return f->render(to, samples); });
}

int adm_render(AdmFile *f, int16_t *to, int samples)
{
	return guarded([&]() {
		std::vector<float> made((size_t)samples * 2);
		const int n = f->render(made.data(), samples);
		const uint32_t channels = f->info.channels;
		const float back = 1 / (0.5f * f->rate);
		const float *v = made.data();
		for (int i = 0; i < n; i++, v += channels)
		{
			float most = 0;
			for (uint32_t c = 0; c < channels; c++)
				most = std::max(most, std::fabs(v[c]));
			f->level = std::min(1.0f, f->level + back);
			if (most * f->level > 1)
				f->level = 1 / most;
			for (uint32_t c = 0; c < channels; c++)
				*to++ = (int16_t)std::min(std::max(std::lrintf(v[c] * f->level * 32768.0f), -32768L), 32767L);
		}
		return n;
	});
}

void adm_close(AdmFile *f) { delete f; }
