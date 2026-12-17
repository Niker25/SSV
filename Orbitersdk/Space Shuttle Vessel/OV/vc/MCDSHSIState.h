// MCDS mechanical HSI servo positions and scenario persistence.
#ifndef _MCDS_HSI_STATE_H_
#define _MCDS_HSI_STATE_H_

#include "AtlantisVCComponent.h"

namespace vc
{
	class MCDSHSIState : public AtlantisVCComponent
	{
	public:
		// All positions use the existing normalized animation coordinates.
		enum Channel { HEADING, COURSE, PRIMARY, SECONDARY, CDI, GS, COUNT };
		enum RangeChannel { PRI_MILES, SEC_MILES, RANGE_COUNT };

		explicit MCDSHSIState(Atlantis* sts);

		// Initialize once, then drive each indicator toward its target.
		void BeginStep(int mm);
		void Drive(Channel channel, double target, double simdt);
		double Get(Channel channel) const { return position[channel]; }
		// Encode the displayed range digits; -1 indicates unavailable data.
		int Range(RangeChannel channel, double rangeNM, bool fine);

		bool IsMultiLineSaveState() const override { return true; }
		void OnSaveState(FILEHANDLE scn) const override;
		bool OnReadState(FILEHANDLE scn) override;

	private:
		// Actual needle/card positions and range-wheel digits.
		double position[COUNT] = {0.0, 0.0, 0.0, 0.0, 0.5, 0.5};
		int ranges[RANGE_COUNT] = {-1, -1};
		// First-step initialization and scenario restoration.
		bool started = false, restored = false;
		bool initialStep = false, holdStep = false;
	};
}

#endif
