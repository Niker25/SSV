// MCDS AMI/AVVI retained display positions and scenario state.
#ifndef _MCDS_TAPE_STATE_H_
#define _MCDS_TAPE_STATE_H_

#include "AtlantisVCComponent.h"
#include <cmath>
#include <cstdio>

namespace vc
{
	// Stores actual indicated positions, rather than unsmoothed input samples.
	// ALPHA is in degrees, ALT ACCEL is an animation fraction, and the
	// six moving tape channels use calibrated UV offsets.
	class MCDSTapeState : public AtlantisVCComponent
	{
	public:
		enum Channel { ALPHA, ACCEL, MVEL, EAS, ALT_ACCEL, ALT_RATE, ALT, RDR_ALT, COUNT };

		explicit MCDSTapeState(Atlantis* sts) : AtlantisVCComponent(sts, "MCDS_TAPES")
		{
			position[ALT_ACCEL] = 0.5;
		}

		static double AccelOffset(double value)
		{
			return value * (value >= 0.0 ? 6.148162497 : 12.296324994) / 1719.0;
		}
		static double MachOffset(double value) { return -value * 315.957614614 / 9845.0; }
		static double EASOffset(double value) { return -value * 6.714094 / 4069.0; }
		static double AltAccelPosition(double value) { return (value + 13.3) / 26.6; }
		static double AltRateOffset(double value)
		{
			const double magnitude = std::fabs(value);
			const double offset = magnitude <= 740.0 ? magnitude * 1.85 : 1369.0 + (magnitude - 740.0) * 0.296;
			return (value >= 0.0 ? -offset : offset) / 5120.0;
		}
		static double AltitudeOffset(double value)
		{
			double offset;
			if (value < -100.0) offset = -74.0 + (value + 100.0) * 0.37;
			else if (value < 0.0) offset = value * 0.74;
			else if (value <= 500.0) offset = value * 0.555;
			else if (value <= 1500.0) offset = 277.5 + (value - 500.0) * 0.37;
			else if (value <= 100000.0) offset = 647.5 + (value - 1500.0) * 0.037;
			else offset = 4292.0 + (value - 100000.0) * 0.0044;
			return offset / 9295.0;
		}
		static double RadarOffset(double value)
		{
			double offset;
			if (value <= 500.0) offset = value * 1.11;
			else if (value <= 1500.0) offset = 555.0 + (value - 500.0) * 0.37;
			else offset = 925.0 + (value - 1500.0) * 0.037;
			return offset / 2048.0;
		}

		void SetMode(int mm, double simdt)
		{
			if (mm <= 0) return;
			if (mm != lastMode)
			{
				const bool inSession = lastMode > 0;
				lastMode = mm;
				slewPreset = false;
				// Restored positions already represent the current major mode.
				if (restoredPositions)
				{
					restoredPositions = false;
					return;
				}
				if (mm != 101 && mm != 301) return;
				slewPreset = inSession && mm == 301;
				if (!slewPreset) DrivePreset(mm, simdt, false);
			}
			if (slewPreset) DrivePreset(mm, simdt, true);
		}

		void Drive(Channel channel, double target, double simdt, double tau, bool smooth)
		{
			// Invalid channels are not driven; keep their last displayed position.
			if (!std::isfinite(target)) return;
			if (!smooth || !initialized[channel] || tau <= 0.0) position[channel] = target;
			else if (simdt > 0.0)
				position[channel] += (target - position[channel]) * (1.0 - std::exp(-simdt / tau));
			initialized[channel] = true;
		}

		double Get(Channel channel) const { return position[channel]; }

		bool IsMultiLineSaveState() const override { return true; }

		void OnSaveState(FILEHANDLE scn) const override
		{
			char line[256];
			sprintf_s(line, sizeof(line), "%.17g %.17g %.17g %.17g %.17g %.17g %.17g %.17g",
				position[ALPHA], position[ACCEL], position[MVEL], position[EAS],
				position[ALT_ACCEL], position[ALT_RATE], position[ALT], position[RDR_ALT]);
			oapiWriteScenario_string(scn, "POSITIONS", line);
		}

		bool OnReadState(FILEHANDLE scn) override
		{
			char* line;
			double restored[COUNT] = {};
			bool valid = false;
			while (oapiReadScenario_nextline(scn, line))
			{
				if (!_strnicmp(line, "@ENDOBJECT", 10))
				{
					if (valid)
					{
						lastMode = -1;
						slewPreset = false;
						restoredPositions = true;
						for (int i = 0; i < COUNT; ++i)
						{
							position[i] = restored[i];
							initialized[i] = true;
						}
					}
					return true;
				}
				if (!_strnicmp(line, "POSITIONS ", 10))
				{
					valid = sscanf_s(line + 10, "%lf %lf %lf %lf %lf %lf %lf %lf",
						&restored[0], &restored[1], &restored[2], &restored[3],
						&restored[4], &restored[5], &restored[6], &restored[7]) == COUNT;
					for (int i = 0; i < COUNT; ++i) valid = valid && std::isfinite(restored[i]);
				}
			}
			return false;
		}

	private:
		// STS 83-0020V1-34, sections 3.12.3 and 3.12.4.
		// Use the existing live-data servo constants for initialization.
		void DrivePreset(int mm, double simdt, bool smooth)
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
			const double tau[COUNT] = { 0.10, 0.25, 0.10, 0.50, 0.15, 0.15, 0.10, 0.0 };
			bool settled = true;
			for (int i = 0; i < COUNT; ++i)
			{
				Drive(static_cast<Channel>(i), target[i], simdt, tau[i], smooth);
				// Finish the exponential response at negligible residual error.
				if (std::fabs(position[i] - target[i]) <= 1e-8) position[i] = target[i];
				else settled = false;
			}
			if (settled) slewPreset = false;
		}

		bool slewPreset = false;
		int lastMode = -1;
		bool restoredPositions = false;
		double position[COUNT] = {};
		bool initialized[COUNT] = {};
	};
}

#endif
