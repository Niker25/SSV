// MCDS AMI/AVVI retained display positions and scenario state.
#ifndef _MCDS_TAPE_STATE_H_
#define _MCDS_TAPE_STATE_H_

#include "AtlantisVCComponent.h"

namespace vc
{
	// Retains the displayed tape positions for each panel, independent of live inputs.
	class MCDSTapeState : public AtlantisVCComponent
	{
	public:
		enum Channel { ALPHA, ACCEL, MVEL, EAS, ALT_ACCEL, ALT_RATE, ALT, RDR_ALT, COUNT };

		explicit MCDSTapeState(Atlantis* sts);

		// Instrument values to normalized texture offsets (or animation position).
		static double AccelOffset(double value);
		static double MachOffset(double value);
		static double EASOffset(double value);
		static double AltAccelPosition(double value);
		static double AltRateOffset(double value);
		static double AltitudeOffset(double value);
		static double RadarOffset(double value);

		// Major mode initialization and live indicator updates.
		void SetMode(int mm, double simdt);
		void BeginCommands(double simt, int mm, bool ground, bool wow, bool velocityScale);
		double Command(Channel channel, double value, double period, bool extrapolate = true);
		void Drive(Channel channel, double target, double simdt, double tau, bool smooth);
		void CalibrateTape(Channel channel, const MESHGROUP* g);
		double Get(Channel channel) const { return position[channel]; }

		bool IsMultiLineSaveState() const override { return true; }
		void OnSaveState(FILEHANDLE scn) const override;
		bool OnReadState(FILEHANDLE scn) override;

	private:
		double MaxSlewRate(Channel channel) const;
		void DrivePreset(int mm, double simdt, bool smooth);

		// ALPHA in degrees, ALT_ACCEL in animation units, other tapes in UV offsets.
		// uvPerMetre converts physical servo travel to texture movement.
		double position[COUNT] = {0.0, 0.0, 0.0, 0.0, 0.5, 0.0, 0.0, 0.0};
		double uvPerMetre[COUNT] = {};

		// Initialization and mode transitions.
		int lastMode = -1;
		bool restoredPositions = false, initialStep = false, slewPreset = false;

		// Source sample, estimated rate and last commanded value for each tape.
		struct Sample
		{
			double value = 0.0, time = 0.0, next = 0.0, slope = 0.0, command = 0.0;
			bool valid = false;
		};
		Sample samples[COUNT] = {};
		// Shared command clock and conditions that invalidate previous samples.
		int commandMode = -1;
		bool commandGround = false, commandWOW = false, commandVelocityScale = false, commandDue = false;
		double commandTime = 0.0, nextCommand = 0.0;
	};
}

#endif
