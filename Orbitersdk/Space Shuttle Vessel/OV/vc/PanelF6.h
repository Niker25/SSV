/****************************************************************************
  This file is part of Space Shuttle Vessel

  Panel F6 definition



  Space Shuttle Vessel is free software; you can redistribute it and/or
  modify it under the terms of the GNU General Public License as published by
  the Free Software Foundation; either version 2 of the License, or
  (at your option) any later version.

  Space Shuttle Vessel is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; without even the implied warranty of
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
  GNU General Public License for more details.

  You should have received a copy of the GNU General Public License
  along with Space Shuttle Vessel; if not, write to the Free Software
  Foundation, Inc., 59 Temple Place, Suite 330, Boston, MA  02111-1307  USA

  See https://www.gnu.org/licenses/old-licenses/gpl-2.0.en.html or
  file SSV-LICENSE.txt for more details.

  **************************************************************************/
/******* SSV File Modification Notice *******
Date         Developer
2020/04/01   GLS
2020/05/08   GLS
2020/05/10   GLS
2020/06/20   GLS
2021/08/24   GLS
2021/12/26   GLS
2022/08/05   GLS
2022/08/27   GLS
2022/09/29   GLS
********************************************/
/****************************************************************************
  This file is part of Space Shuttle Ultra

  Panel F6 definition



  Space Shuttle Ultra is free software; you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation; either version 2 of the License, or
  (at your option) any later version.

  Space Shuttle Ultra is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; without even the implied warranty of
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
  GNU General Public License for more details.

  You should have received a copy of the GNU General Public License
  along with Space Shuttle Ultra; if not, write to the Free Software
  Foundation, Inc., 59 Temple Place, Suite 330, Boston, MA  02111-1307  USA

  See https://www.gnu.org/licenses/old-licenses/gpl-2.0.en.html or
  file Doc\Space Shuttle Ultra\GPL.txt for more details.

  **************************************************************************/
#ifndef _VC_PANELF6_H_
#define _VC_PANELF6_H_


#include "AtlantisPanel.h"


namespace vc
{
	class MDU;
	class MCDSTapeState;
	class StdSwitch2;
	class StdSwitch3;
	class LockableLever2;
	class StandardTalkback3;
	class StandardSwitchCover;
	class PushButtonIndicatorSingleLight;
	class StandardDoubleLight;
	class RotarySwitchPotentiometer;


	class PanelF6: public AtlantisPanel
	{
		MDU* pCDR1;
		MDU* pCDR2;
		//StdSwitch3* pHSISelectMode;
		//StdSwitch3* pHSISelectSource;
		//StdSwitch3* pHSISelectChannel;
		LockableLever2* pFltCntlrPower;
		StdSwitch3* pADIAttitude;
		StdSwitch3* pADIError;
		StdSwitch3* pADIRate;
		//StdSwitch3* pAirData;

		StandardTalkback3* pLandingGearTB[3];

		StandardSwitchCover* pLandingGearArmDeployCover[2];
		PushButtonIndicatorSingleLight *pLandingGearArmDeploy[2];

		StandardDoubleLight* pRCSCommand[3];
		StandardDoubleLight* pRangeSafeArm;

		PushButtonIndicatorSingleLight* pAbort;

		StdSwitch3* pHUDMode;
		RotarySwitchPotentiometer* pHUDBrightness;
		StdSwitch3* pHUDBright;

		StdSwitch2* pRDRALTM;

	public:
		explicit PanelF6(Atlantis* _sts, bool hasMEDS);
		virtual ~PanelF6();

		void DefineVC() override;
		void RegisterVC() override;
		void Realize() override;
		void OnPreStep(double simt, double simdt, double mjd) override;
		void DefineVCAnimations();
		void VisualCreated() override;

		bool bHasMEDS = false;

		UINT anim_adiR = -1, anim_adiP = -1, anim_adiY = -1;
		MGROUP_TRANSFORM* mgr_adiR = nullptr, * mgr_adiP = nullptr, * mgr_adiY = nullptr;
		ANIMATIONCOMPONENT_HANDLE ach_ADIroll = nullptr, ach_ADIpitch = nullptr, ach_ADIyaw = nullptr;

		//Anim Error Needles//////////////////////////////////////////////////
		UINT anim_needle_RollRateCDR = -1, anim_needle_PitchRateCDR = -1, anim_needle_YawRateCDR = -1;
		MGROUP_TRANSFORM* mgr_needle_RollRateCDR = nullptr, * mgr_needle_PitchRateCDR = nullptr, * mgr_needle_YawRateCDR = nullptr;

		UINT anim_needle_RollErrorCDR = -1, anim_needle_PitchErrorCDR = -1, anim_needle_YawErrorCDR = -1;
		MGROUP_TRANSFORM* mgr_needle_RollErrorCDR = nullptr, * mgr_needle_PitchErrorCDR = nullptr, * mgr_needle_YawErrorCDR = nullptr;

		//AMI
		DEVMESHHANDLE hF6_dev = nullptr;
		MCDSTapeState* pTapeState = nullptr;
		void ApplyTapePositions();
		// PASS AMI/AVVI sample-and-hold state (simulation seconds).
		int tapeSampleMode = -1;
		double tapeLastTime = 0.0, tapeNextFast = 0.0, tapeNextEAS = 0.0;
		bool tapeSampleGround = false;
		double tapeAlpha = 0.0, tapeMach = 0.0, tapeSpeed = 0.0, tapeEAS = 0.0;
		double tapeHdot = 0.0, tapeAltitude = 0.0, tapeAltAccel = 0.0;
		// Per-panel ACCEL sample-and-hold state.
		double accelSampleValue = 0.0;
		double accelLastSampleTime = 0.0;
		double accelNextSampleTime = 0.0;
		int accelSampleMode = -1;
		bool accelSampleOnGround = false;
		bool accelSampleValid = false;
		std::vector<NTVERTEX> alpha1Vtx, alpha2Vtx, accelVtx, mVtx, ktVtx, hdotVtx, altVtx, rdrVtx;
		std::vector<WORD> alpha1Idx, alpha2Idx, accelIdx, mIdx, ktIdx, hdotIdx, altIdx, rdrIdx;
		std::vector<float> alpha1TV, alpha2TV, accelTV, mTV, ktTV, hdotTV, altTV, rdrTV;
		GROUPEDITSPEC alpha1Edit = {}, alpha2Edit = {}, accelEdit = {}, mEdit = {}, ktEdit = {}, hdotEdit = {}, altEdit = {}, rdrEdit = {};

		UINT anim_needle_alpha = -1, anim_needle_alt = -1;
		MGROUP_TRANSFORM* mgr_needle_alpha = nullptr, *mgr_needle_alt = nullptr;

		//HSI
		UINT anim_compass_card = -1, anim_course_pointer = -1, anim_hsi_cdi = -1, anim_primary_bearing = -1, anim_secondary_bearing = -1, anim_needle_gs = -1;
		MGROUP_TRANSFORM* mgr_compass_card = nullptr, *mgr_hsi_cdi = nullptr, *mgr_course_pointer = nullptr, *mgr_primary_bearing = nullptr, *mgr_secondary_bearing = nullptr, *mgr_needle_gs = nullptr;
		ANIMATIONCOMPONENT_HANDLE ach_compass_card = nullptr, ach_hsi_cdi = nullptr, ach_course_pointer = nullptr;



	};
}

#endif// _VC_PANELF6_H_
