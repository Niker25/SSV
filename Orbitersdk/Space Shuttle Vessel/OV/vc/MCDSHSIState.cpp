// MCDS mechanical HSI servo positions and scenario persistence.
#include "MCDSHSIState.h"
#include "../Atlantis.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace
{
	// Provisional, uncalibrated mechanical servo speed limits.
	// Rotary indicators: 90 degrees/s. Linear needles: one full stroke/s.
	constexpr double RotarySpeed = 0.25;
	constexpr double NeedleSpeed = 1.0;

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
		// Direct initialization is allowed once, on the first valid major
		// mode of a scenario without saved positions (even if HSI is OFF).
		// Entering any later mode must not reinitialize the instruments.
		initialStep = mm > 0 && !started && !restored;
		holdStep = !started && restored;
		if (mm > 0) started = true;
	}

	void MCDSHSIState::Drive(Channel channel, double target, double simdt)
	{
		if (holdStep || !std::isfinite(target)) return;
		const bool circular = channel <= SECONDARY;
		target = circular ? Wrap(target) : std::fmax(0.0, std::fmin(1.0, target));
		if (initialStep)
		{
			position[channel] = target;
			return;
		}
		if (!std::isfinite(simdt) || simdt <= 0.0) return;

		// Follow current live data directly unless it exceeds the servo
		// speed; no sampling, smoothing or prediction. Rotary channels
		// take the shortest path across the zero/360-degree boundary.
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

	// PASS User's Guide, table 4.7.2-2: whole NM during ENTRY,
	// tenths during TAEM/A-L at <=999 NM and <=6000 ft/s.
	// Preserve the existing coarse encoding until the manual's units-wheel
	// zero rule is resolved. The four-digit mesh has no decimal annunciator.
	// Save the actual digits (not the underlying range or resolution mode).
	int MCDSHSIState::Range(RangeChannel channel, double rangeNM, bool fine)
	{
		if (!std::isfinite(rangeNM) || rangeNM < 0.0 || rangeNM > 3999.0) return -1;
		const double scale = (fine && rangeNM <= 999.0) ? 10.0 : 1.0;
		if (!holdStep) ranges[channel] = static_cast<int>(rangeNM * scale + 0.5);
		return ranges[channel];
	}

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
