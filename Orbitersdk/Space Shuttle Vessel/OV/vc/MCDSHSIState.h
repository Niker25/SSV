// MCDS mechanical HSI servo positions and scenario persistence.
#ifndef _MCDS_HSI_STATE_H_
#define _MCDS_HSI_STATE_H_

#include "AtlantisVCComponent.h"
#include <cmath>
#include <cstdio>

namespace vc
{
	class MCDSHSIState : public AtlantisVCComponent
	{
	public:
		// All positions use the existing normalized animation coordinates.
		enum Channel { HEADING, COURSE, PRIMARY, SECONDARY, CDI, GS, COUNT };
		enum RangeChannel { PRI_MILES, SEC_MILES, RANGE_COUNT };

		explicit MCDSHSIState(Atlantis* sts) : AtlantisVCComponent(sts, "MCDS_HSI") {}

		void BeginStep(int mm)
		{
			// Direct initialization is allowed once, on the first valid major
			// mode of a scenario without saved positions (even if HSI is OFF).
			// Entering any later mode must not reinitialize the instruments.
			initialStep = mm > 0 && !started && !restored;
			holdStep = !started && restored;
			if (mm > 0) started = true;
		}

		void Drive(Channel channel, double target, double simdt)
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

		double Get(Channel channel) const { return position[channel]; }

		// PASS User's Guide, table 4.7.2-2: whole NM during ENTRY,
		// tenths during TAEM/A-L at <=999 NM and <=6000 ft/s.
		// Preserve the existing coarse encoding until the manual's units-wheel
		// zero rule is resolved. The four-digit mesh has no decimal annunciator.
		// Save the actual digits (not the underlying range or resolution mode).
		int Range(RangeChannel channel, double rangeNM, bool fine)
		{
			if (!std::isfinite(rangeNM) || rangeNM < 0.0 || rangeNM > 3999.0) return -1;
			const double scale = (fine && rangeNM <= 999.0) ? 10.0 : 1.0;
			if (!holdStep) ranges[channel] = static_cast<int>(rangeNM * scale + 0.5);
			return ranges[channel];
		}

		bool IsMultiLineSaveState() const override { return true; }

		void OnSaveState(FILEHANDLE scn) const override
		{
			char line[256];
			sprintf_s(line, sizeof(line), "%.17g %.17g %.17g %.17g %.17g %.17g %d %d",
				position[HEADING], position[COURSE], position[PRIMARY], position[SECONDARY],
				position[CDI], position[GS], ranges[PRI_MILES], ranges[SEC_MILES]);
			oapiWriteScenario_string(scn, "ANIMATION_POSITIONS", line);
		}

		bool OnReadState(FILEHANDLE scn) override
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
						for (int i = 0; i < COUNT; ++i) position[i] = value[i];
						for (int i = 0; i < RANGE_COUNT; ++i) ranges[i] = wheels[i];
						restored = true;
						started = false;
					}
					return true;
				}
				if (!_strnicmp(line, "ANIMATION_POSITIONS ", 20))
				{
					valid = sscanf_s(line + 20, "%lf %lf %lf %lf %lf %lf %d %d",
						&value[0], &value[1], &value[2], &value[3],
						&value[4], &value[5], &wheels[0], &wheels[1]) == 8;
					for (int i = 0; i < COUNT; ++i)
						valid = valid && std::isfinite(value[i]) && value[i] >= 0.0 && value[i] <= 1.0;
					for (int i = 0; i < RANGE_COUNT; ++i)
						valid = valid && wheels[i] >= -1 && wheels[i] <= 9999;
				}
			}
			return false;
		}

	private:
		// Provisional, uncalibrated mechanical servo speed limits.
		// Rotary indicators: 90 degrees/s. Linear needles: one full stroke/s.
		static constexpr double RotarySpeed = 0.25;
		static constexpr double NeedleSpeed = 1.0;

		double position[COUNT] = {0.0, 0.0, 0.0, 0.0, 0.5, 0.5};
		int ranges[RANGE_COUNT] = {-1, -1};
		bool started = false, restored = false;
		bool initialStep = false, holdStep = false;

		static double Wrap(double angle)
		{
			const double wrapped = std::fmod(angle, 1.0);
			return wrapped < 0.0 ? wrapped + 1.0 : wrapped;
		}
	};
}

#endif
