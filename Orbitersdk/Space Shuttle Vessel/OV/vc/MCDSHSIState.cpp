// MCDS mechanical HSI servo positions and scenario persistence.
#include "MCDSHSIState.h"
#include "../Atlantis.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace
{
	// Estimated servo limits: rotary indicators at 90 deg/s, linear needles at one stroke/s.
	constexpr double RotarySpeed = 0.25;
	constexpr double NeedleSpeed = 1.0;

	// Normalize a rotary animation position to one revolution.
	double Wrap(double angle)
	{
		const double wrapped = std::fmod(angle, 1.0);
		return wrapped < 0.0 ? wrapped + 1.0 : wrapped;
	}
}

namespace vc
{
	MCDSHSIState::MCDSHSIState(Atlantis* sts) : AtlantisVCComponent(sts, "MCDS_HSI") {}

	void MCDSHSIState::BeginStep(int mm)
	{
		// Snap only on first initialization without saved positions, even if HSI is OFF.
		// Hold restored positions for the first valid major mode; later modes use servo travel.
		initialStep = mm > 0 && !started && !restored;
		holdStep = !started && restored;
		if (mm > 0) started = true;
	}

	void MCDSHSIState::Drive(Channel channel, double target, double simdt)
	{
		if (holdStep || !std::isfinite(target)) return;
		// The card and pointers wrap; CDI and GS are limited to their linear stroke.
		const bool circular = channel <= SECONDARY;
		target = circular ? Wrap(target) : std::fmax(0.0, std::fmin(1.0, target));
		if (initialStep)
		{
			position[channel] = target;
			return;
		}
		if (!std::isfinite(simdt) || simdt <= 0.0) return;

		// Follow live targets directly within the servo limit, without smoothing.
		// Rotary channels travel the shortest path across 0/360 degrees.
		double error = target - position[channel];
		if (circular) error = std::remainder(error, 1.0);
		const double limit = (circular ? RotarySpeed : NeedleSpeed) * simdt;
		if (std::fabs(error) <= limit) position[channel] = target;
		else
		{
			position[channel] += std::copysign(limit, error);
			if (circular) position[channel] = Wrap(position[channel]);
		}
	}

	// Range wheels: PASS User's Guide, table 4.7.2-2 (whole NM in ENTRY,
	// tenths in TAEM/A-L at <=999 NM and <=6000 ft/s).
	// Coarse encoding is retained pending the units-wheel zero rule; the mesh has no decimal annunciator.
	int MCDSHSIState::Range(RangeChannel channel, double rangeNM, bool fine)
	{
		if (!std::isfinite(rangeNM) || rangeNM < 0.0 || rangeNM > 3999.0) return -1;
		const double scale = (fine && rangeNM <= 999.0) ? 10.0 : 1.0;
		if (!holdStep) ranges[channel] = static_cast<int>(rangeNM * scale + 0.5);
		return ranges[channel];
	}

	// Scenario persistence: save actual animation positions and range-wheel digits.
	void MCDSHSIState::OnSaveState(FILEHANDLE scn) const
	{
		char line[256];
		sprintf_s(line, sizeof(line), "%.17g %.17g %.17g %.17g %.17g %.17g %d %d",
			position[HEADING], position[COURSE], position[PRIMARY], position[SECONDARY],
			position[CDI], position[GS], ranges[PRI_MILES], ranges[SEC_MILES]);
		oapiWriteScenario_string(scn, "ANIMATION_POSITIONS", line);
	}

	bool MCDSHSIState::OnReadState(FILEHANDLE scn)
	{
		char* line;
		double value[COUNT] = {};
		int wheels[RANGE_COUNT] = {-1, -1};
		bool valid = false;
		while (oapiReadScenario_nextline(scn, line))
		{
			if (!_strnicmp(line, "@ENDOBJECT", 10))
			{
				// Restore the complete set only after validating every field.
				if (valid)
				{
					std::copy_n(value, COUNT, position);
					std::copy_n(wheels, RANGE_COUNT, ranges);
					restored = true;
					started = false;
				}
				return true;
			}
			if (!_strnicmp(line, "ANIMATION_POSITIONS ", 20))
			{
				valid = sscanf_s(line + 20, "%lf %lf %lf %lf %lf %lf %d %d",
					&value[0], &value[1], &value[2], &value[3],
					&value[4], &value[5], &wheels[0], &wheels[1]) == COUNT + RANGE_COUNT;
				for (double pos : value)
					valid = valid && std::isfinite(pos) && pos >= 0.0 && pos <= 1.0;
				for (int range : wheels)
					valid = valid && range >= -1 && range <= 9999;
			}
		}
		return false;
	}
}
