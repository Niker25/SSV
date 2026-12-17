// MCDS AMI/AVVI retained display positions and scenario state.
#include "MCDSTapeState.h"
#include "../Atlantis.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace
{
	// DDS heights in pixels, used to normalize tape travel.
	// ALPHA and ALT_ACCEL are animation channels and do not use these heights.
	constexpr double TextureHeight[vc::MCDSTapeState::COUNT] = {
		1.0, 1719.0, 9845.0, 4069.0, 1.0, 12000.0, 9295.0, 2048.0
	};

	// Estimated mechanical tape speed (m/s), with a pixel/s fallback before mesh calibration.
	constexpr double TapeSpeed = 0.15;
	constexpr double FallbackPixelSpeed = 1600.0;
	// FSSR 3.15: common 80 ms indicator command cycle.
	constexpr double CommandPeriod = 0.080;
}

namespace vc
{
	MCDSTapeState::MCDSTapeState(Atlantis* sts) : AtlantisVCComponent(sts, "MCDS_TAPES") {}

	// Artwork calibration: convert engineering values to tape offsets.
	double MCDSTapeState::AccelOffset(double value)
	{
		return value * (value >= 0.0 ? 6.148162497 : 12.296324994) / TextureHeight[ACCEL];
	}

	double MCDSTapeState::MachOffset(double value) { return -value * 315.957614614 / TextureHeight[MVEL]; }

	double MCDSTapeState::EASOffset(double value) { return -value * 6.714094 / TextureHeight[EAS]; }

	double MCDSTapeState::AltAccelPosition(double value) { return (value + 13.3) / 26.6; }

	// Symmetric altitude-rate scale with a pitch change at +/-740 ft/s.
	double MCDSTapeState::AltRateOffset(double value)
	{
		const double magnitude = std::fabs(value);
		const double offset = magnitude <= 740.0 ? magnitude * 5.94 : 4395.6 + (magnitude - 740.0) * 0.522;
		return (value >= 0.0 ? -offset : offset) / TextureHeight[ALT_RATE];
	}

	// ALT and RDR ALT use different pitches across their graduated ranges.
	double MCDSTapeState::AltitudeOffset(double value)
	{
		double offset;
		if (value < -100.0) offset = -74.0 + (value + 100.0) * 0.37;
		else if (value < 0.0) offset = value * 0.74;
		else if (value <= 500.0) offset = value * 0.555;
		else if (value <= 1500.0) offset = 277.5 + (value - 500.0) * 0.37;
		else if (value <= 100000.0) offset = 647.5 + (value - 1500.0) * 0.037;
		else offset = 4292.0 + (value - 100000.0) * 0.0044;
		return offset / TextureHeight[ALT];
	}

	double MCDSTapeState::RadarOffset(double value)
	{
		double offset;
		if (value <= 500.0) offset = value * 1.11;
		else if (value <= 1500.0) offset = 555.0 + (value - 500.0) * 0.37;
		else offset = 925.0 + (value - 1500.0) * 0.037;
		return offset / TextureHeight[RDR_ALT];
	}

	void MCDSTapeState::SetMode(int mm, double simdt)
	{
		// Snap to live data only on the first valid step without saved positions.
		initialStep = mm > 0 && lastMode <= 0 && !restoredPositions;
		if (mm <= 0) return;
		if (mm != lastMode)
		{
			const bool inSession = lastMode > 0;
			lastMode = mm;
			slewPreset = false;
			// Do not overwrite restored positions with a startup preset.
			if (restoredPositions)
			{
				restoredPositions = false;
				return;
			}
			// OPS 101 and 301 have presets; slew only when entering them during a running session.
			if (mm != 101 && mm != 301) return;
			slewPreset = inSession;
			if (!slewPreset) DrivePreset(mm, simdt, false);
		}
		if (slewPreset) DrivePreset(mm, simdt, true);
	}

	// Command timing: FSSR 3.15 specifies a common 80 ms indicator cycle.
	void MCDSTapeState::BeginCommands(double simt, int mm, bool ground, bool wow, bool velocityScale)
	{
		// Discard sample history when operating conditions change or time moves backward.
		const bool reset = mm != commandMode || ground != commandGround || wow != commandWOW || simt < commandTime;
		if (reset)
		{
			for (auto& sample : samples) sample = Sample{};
			nextCommand = simt;
		}
		// A Mach/velocity scale change invalidates only the M/VEL sample.
		else if (velocityScale != commandVelocityScale) samples[MVEL] = Sample{};
		commandMode = mm;
		commandGround = ground;
		commandWOW = wow;
		commandVelocityScale = velocityScale;
		commandTime = simt;
		// Advance to the next scheduled cycle without accumulating timing drift.
		commandDue = simt >= nextCommand;
		if (commandDue) nextCommand += (std::floor((simt - nextCommand) / CommandPeriod) + 1.0) * CommandPeriod;
	}

	// Sample at the source cadence; hold or extrapolate between samples.
	double MCDSTapeState::Command(Channel channel, double value, double period, bool extrapolate)
	{
		Sample& s = samples[channel];
		if (!std::isfinite(value)) { s = Sample{}; return value; }
		if (!s.valid || commandTime >= s.next)
		{
			// Estimate the rate from the two most recent source values.
			const double dt = commandTime - s.time;
			s.slope = s.valid && dt > 0.0 && extrapolate ? (value - s.value) / dt : 0.0;
			s.next = s.valid ? s.next + (std::floor((commandTime - s.next) / period) + 1.0) * period : commandTime + period;
			s.value = value;
			s.time = commandTime;
			if (!s.valid) s.command = value;
			s.valid = true;
		}
		// After the initial sample, update the command only on an indicator cycle.
		if (commandDue) s.command = s.value + s.slope * (commandTime - s.time);
		return s.command;
	}

	// Servo response: move toward the commanded position at a limited speed.
	void MCDSTapeState::Drive(Channel channel, double target, double simdt, double tau, bool smooth)
	{
		// Invalid channels are not driven; keep their last displayed position.
		if (!std::isfinite(target)) return;
		if (!smooth || initialStep) position[channel] = target;
		else if (simdt > 0.0)
		{
			// First-order response, followed by the mechanical slew-rate limit.
			const double error = target - position[channel];
			const double step = tau > 0.0 ? error * (1.0 - std::exp(-simdt / tau)) : error;
			const double limit = MaxSlewRate(channel) * simdt;
			position[channel] += std::copysign(std::fmin(std::fabs(step), limit), step);
		}
	}

	// Mesh calibration: calculate UV travel per metre at constant U.
	// This gives a common physical tape speed even on tilted panels.
	void MCDSTapeState::CalibrateTape(Channel channel, const MESHGROUP* g)
	{
		if (!g || !g->Vtx || !g->Idx) return;
		double best = 0.0;
		for (DWORD i = 0; i + 2 < g->nIdx; i += 3)
		{
			const auto& a = g->Vtx[g->Idx[i]];
			const auto& b = g->Vtx[g->Idx[i + 1]];
			const auto& c = g->Vtx[g->Idx[i + 2]];
			const double u1 = b.tu - a.tu, u2 = c.tu - a.tu;
			const double v1 = b.tv - a.tv, v2 = c.tv - a.tv;
			const double det = u1 * v2 - u2 * v1;
			// Use the valid triangle with the largest UV determinant.
			const double absDet = std::fabs(det);
			if (absDet <= best || absDet < 1e-12) continue;
			const double x = (u1 * (c.x - a.x) - u2 * (b.x - a.x)) / det;
			const double y = (u1 * (c.y - a.y) - u2 * (b.y - a.y)) / det;
			const double z = (u1 * (c.z - a.z) - u2 * (b.z - a.z)) / det;
			const double length = std::sqrt(x*x + y*y + z*z);
			if (std::isfinite(length) && length > 1e-9)
			{
				uvPerMetre[channel] = 1.0 / length;
				best = absDet;
			}
		}
	}

	// Scenario persistence: save displayed positions, not source samples.
	void MCDSTapeState::OnSaveState(FILEHANDLE scn) const
	{
		char line[256];
		sprintf_s(line, sizeof(line), "%.17g %.17g %.17g %.17g %.17g %.17g %.17g %.17g",
			position[ALPHA], position[ACCEL], position[MVEL], position[EAS],
			position[ALT_ACCEL], position[ALT_RATE], position[ALT], position[RDR_ALT]);
		oapiWriteScenario_string(scn, "POSITIONS", line);
	}

	bool MCDSTapeState::OnReadState(FILEHANDLE scn)
	{
		char* line;
		double restored[COUNT] = {};
		bool valid = false;
		while (oapiReadScenario_nextline(scn, line))
		{
			if (!_strnicmp(line, "@ENDOBJECT", 10))
			{
				// Apply only a complete, valid set of saved positions.
				if (valid)
				{
					lastMode = -1;
					slewPreset = false;
					restoredPositions = true;
					std::copy_n(restored, COUNT, position);
				}
				return true;
			}
			if (!_strnicmp(line, "POSITIONS ", 10))
			{
				valid = sscanf_s(line + 10, "%lf %lf %lf %lf %lf %lf %lf %lf",
					&restored[0], &restored[1], &restored[2], &restored[3],
					&restored[4], &restored[5], &restored[6], &restored[7]) == COUNT;
				for (double value : restored) valid = valid && std::isfinite(value);
			}
		}
		return false;
	}

	double MCDSTapeState::MaxSlewRate(Channel channel) const
	{
		if (channel == ALPHA) return 78.0;
		if (channel == ALT_ACCEL) return 1.0;
		if (uvPerMetre[channel] > 0.0) return TapeSpeed * uvPerMetre[channel];
		// Until the mesh is available, assume equal physical pixel pitch.
		return FallbackPixelSpeed / TextureHeight[channel];
	}

	// OPS 101/301 presets (STS 83-0020V1-34, sections 3.12.3 and 3.12.4).
	// Use the same servo response as live indications.
	void MCDSTapeState::DrivePreset(int mm, double simdt, bool smooth)
	{
		const bool launch = mm == 101;
		const double target[COUNT] = {
			launch ? 0.0 : 40.0,
			AccelOffset(launch ? 32.0 : 0.0),
			MachOffset(launch ? 0.0 : 24.4), EASOffset(0.0),
			AltAccelPosition(0.0), AltRateOffset(launch ? 0.0 : -530.0),
			AltitudeOffset(launch ? 0.0 : 92.0 * (1852.0 / 0.3048)),
			RadarOffset(launch ? 0.0 : 5000.0)
		};
		static constexpr double tau[COUNT] = { 0.10, 0.25, 0.10, 0.50, 0.15, 0.15, 0.10, 0.0 };
		bool settled = true;
		for (int i = 0; i < COUNT; ++i)
		{
			Drive(static_cast<Channel>(i), target[i], simdt, tau[i], smooth);
			// Snap the final small residual so the preset can finish.
			if (std::fabs(position[i] - target[i]) <= 1e-8) position[i] = target[i];
			else settled = false;
		}
		if (settled) slewPreset = false;
	}
}
