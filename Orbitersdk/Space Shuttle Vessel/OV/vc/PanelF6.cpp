/******* SSV File Modification Notice *******
Date         Developer
2020/05/10   GLS
2020/06/20   GLS
2020/06/23   GLS
2021/06/02   GLS
2021/08/24   GLS
2022/03/24   GLS
2022/03/26   GLS
2022/04/20   GLS
2022/05/29   GLS
2022/08/05   GLS
2022/08/27   GLS
2022/09/29   GLS
2024/12/30   GLS
2026/12/01   GLS
********************************************/
#include "PanelF6.h"
#include "MCDSTapeState.h"
#include "MCDSHSIState.h"
#include <limits>
#include <cmath>
#include "MDU.h"
#include "StandardSwitch.h"
#include "Talkback.h"
#include "PushButtonIndicator.h"
#include "StandardSwitchCover.h"
#include "StandardLight.h"
#include "RotarySwitchPotentiometer.h"
#include "../Atlantis.h"
#include "../ParameterValues.h"
#include "vc_defs.h"
#include "../meshres_vc_f6.h"
#include "../dps/IDP.h"


namespace vc {

	PanelF6::PanelF6(Atlantis* _sts, bool hasMEDS)
		: AtlantisPanel(_sts, "F6")
	{
		// Retained instrument state is registered only for the MCDS configuration.
		bHasMEDS = hasMEDS;
		if (!bHasMEDS)
		{
			Add(pTapeState = new MCDSTapeState(_sts));
			Add(pHSIState = new MCDSHSIState(_sts));
		}

		if (bHasMEDS) DefineMesh(MESHNAME_PANELF6);
		else DefineMesh( MESHNAME_PANELF6_MCD );

		Add(pCDR1 = new MDU(_sts, "CDR1", MDUID_CDR1));
		Add(pCDR2 = new MDU(_sts, "CDR2", MDUID_CDR2));
		// The MCDS F6 mesh does not contain the MEDS flight controller power switch.
		if (bHasMEDS) Add(pFltCntlrPower = new LockableLever2(_sts, "FLT CNTLR POWER"));
		Add( pADIAttitude = new StdSwitch3( _sts, "ADI ATTITUDE" ) );
		Add( pADIError = new StdSwitch3( _sts, "ADI ERROR" ) );
		Add( pADIRate = new StdSwitch3( _sts, "ADI RATE" ) );

		if (bHasMEDS)
		{
			pFltCntlrPower->SetLabel(0, "OFF");
			pFltCntlrPower->SetLabel(1, "ON");
		}
		pADIAttitude->SetLabel( 0, "REF" );
		pADIAttitude->SetLabel( 1, "LVLH" );
		pADIAttitude->SetLabel( 2, "INRTL" );
		pADIError->SetLabel( 0, "LOW" );
		pADIError->SetLabel( 1, "MED" );
		pADIError->SetLabel( 2, "HIGH" );
		pADIRate->SetLabel( 0, "LOW" );
		pADIRate->SetLabel( 1, "MED" );
		pADIRate->SetLabel( 2, "HIGH" );

		Add( pLandingGearTB[0] = new StandardTalkback3( _sts, "LANDING GEAR NOSE" ) );
		Add( pLandingGearTB[1] = new StandardTalkback3( _sts, "LANDING GEAR LEFT" ) );
		Add( pLandingGearTB[2] = new StandardTalkback3( _sts, "LANDING GEAR RIGHT" ) );

		Add( pLandingGearArmDeployCover[0] = new StandardSwitchCover( _sts, "LANDING GEAR ARM COVER" ) );
		Add( pLandingGearArmDeployCover[1] = new StandardSwitchCover( _sts, "LANDING GEAR DN COVER" ) );

		Add( pLandingGearArmDeploy[0] = new PushButtonIndicatorSingleLight( _sts, "LANDING GEAR ARM" ) );
		Add( pLandingGearArmDeploy[1] = new PushButtonIndicatorSingleLight( _sts, "LANDING GEAR DN" ) );

		Add( pRCSCommand[0] = new StandardDoubleLight( _sts, "RCS COMMAND ROLL" ) );
		Add( pRCSCommand[1] = new StandardDoubleLight( _sts, "RCS COMMAND PITCH" ) );
		Add( pRCSCommand[2] = new StandardDoubleLight( _sts, "RCS COMMAND YAW" ) );

		Add( pRangeSafeArm = new StandardDoubleLight( _sts, "RANGE SAFE ARM" ) );// using double light because of 4 inputs

		Add( pAbort = new PushButtonIndicatorSingleLight( _sts, "ABORT" ) );

		Add( pHUDMode = new StdSwitch3( _sts, "HUD MODE" ) );
		Add( pHUDBrightness = new RotarySwitchPotentiometer( _sts, "HUD BRIGHTNESS" ) );
		Add( pHUDBright = new StdSwitch3( _sts, "HUD BRIGHT" ) );

		pHUDMode->SetLabel( 0, "DCLT" );
		pHUDMode->SetLabel( 1, "NORM" );
		pHUDMode->SetLabel( 2, "TEST" );
		pHUDMode->SetSpringLoaded( true, 0 );

		pHUDBright->SetLabel( 0, "MAN NIGHT" );
		pHUDBright->SetLabel( 1, "AUTO" );
		pHUDBright->SetLabel( 2, "MAN DAY" );

		if (bHasMEDS)
		{
			// The commander radar altimeter switch is not on MCDS F6.
			Add( pRDRALTM = new StdSwitch2( _sts, "RDR ALTM" ) );
			pRDRALTM->SetLabel( 0, "2" );
			pRDRALTM->SetLabel( 1, "1" );
			pRDRALTM->SetInitialPosition( 1 );
		}
	}

	PanelF6::~PanelF6()
	{
		delete mgr_adiR;
		delete mgr_adiP;
		delete mgr_adiY;
		delete mgr_needle_RollRateCDR;
		delete mgr_needle_PitchRateCDR;
		delete mgr_needle_YawRateCDR;
		delete mgr_needle_RollErrorCDR;
		delete mgr_needle_PitchErrorCDR;
		delete mgr_needle_YawErrorCDR;
		delete mgr_needle_alpha;
		delete mgr_needle_alt;
	}

	void PanelF6::DefineVC()
	{
		VECTOR3 switch_rot = _V(1, 0, 0);
		VECTOR3 push_dir = _V( 0.0, -0.258681, 0.965963 );
		VECTOR3 pull_dir = -push_dir;

		AddAIDToMouseEventList( AID_F6 );
		AddAIDToMouseEventList( AID_F6_MDU );
		AddAIDToMouseEventList( AID_F6_HUD );

		// MDU material indices differ between the MEDS and MCDS meshes.
		pCDR1->DefineVCGroup( GRP_CDR1_F6_VC );
		if (bHasMEDS) pCDR1->DefineMaterial( MAT_MDU_CDR1_F6_VC );
		else pCDR1->DefineMaterial(15);
		pCDR1->SetMouseRegion( AID_F6_MDU, 0.0f, 0.0f, 0.490755f, 1.0f );

		pCDR2->DefineVCGroup( GRP_CDR2_F6_VC );
		if (bHasMEDS) pCDR2->DefineMaterial( MAT_MDU_CDR2_F6_VC );
		else pCDR2->DefineMaterial(16);
		pCDR2->SetMouseRegion( AID_F6_MDU, 0.514292f, 0.0f, 1.0f, 1.0f );

		if (bHasMEDS)
		{
			pFltCntlrPower->DefineGroup(GRP_SWITCH_5_F6_VC);
			pFltCntlrPower->SetInitialAnimState(0.5);
			pFltCntlrPower->SetReference(_V(-0.734, 1.99, 14.685), switch_rot);
			pFltCntlrPower->SetMouseRegion(AID_F6, 0.383447f, 0.622820f, 0.424394f, 0.795206f);
			pFltCntlrPower->SetPullDirection(pull_dir);
		}

		// ADI switch references and mouse regions depend on the cockpit layout.
		pADIAttitude->DefineGroup( GRP_SWITCH_6_F6_VC );
		pADIAttitude->SetInitialAnimState( 0.5 );

		if (bHasMEDS)
		{
			pADIAttitude->SetReference(_V(0.633, 2.045, 14.7004), switch_rot);
			pADIAttitude->SetMouseRegion(AID_F6, 0.576813f, 0.195323f, 0.617059f, 0.362889f);
		}
		else
		{
			pADIAttitude->SetReference(_V(-0.914530, 2.188198, 14.738081), switch_rot);
			pADIAttitude->SetMouseRegion(AID_F6, 0.023270f, 0.324666f, 0.085643f, 0.393350f);
		}

		pADIError->DefineGroup( GRP_SWITCH_7_F6_VC );
		pADIError->SetInitialAnimState( 0.5 );

		if (bHasMEDS)
		{
			pADIError->SetReference(_V(0.5921, 2.0469, 14.7009), switch_rot);
			pADIError->SetMouseRegion(AID_F6, 0.653861f, 0.186497f, 0.699455f, 0.366683f);
		}
		else
		{
			pADIError->SetReference(_V(-0.878025, 2.189399, 14.738814), switch_rot);
			pADIError->SetMouseRegion(AID_F6, 0.104524f, 0.325578f, 0.143636f, 0.390902f);
		}

		pADIRate->DefineGroup( GRP_SWITCH_8_F6_VC );
		pADIRate->SetInitialAnimState( 0.5 );

		if (bHasMEDS)
		{
			pADIRate->SetReference(_V(0.5627, 2.0463, 14.7008), switch_rot);
			pADIRate->SetMouseRegion(AID_F6, 0.709568f, 0.184330f, 0.752249f, 0.356840f);
		}
		else
		{
			pADIRate->SetReference(_V(-0.851712, 2.188689, 14.738619), switch_rot);
			pADIRate->SetMouseRegion(AID_F6, 0.155135f, 0.325578f, 0.198606f, 0.390902f);
		}

		// Landing gear controls use the corresponding panel geometry.
		pLandingGearTB[0]->DefineMeshGroup( GetVCMeshIndex(), GRP_DS1_F6_VC );

		pLandingGearTB[1]->DefineMeshGroup( GetVCMeshIndex(), GRP_DS2_F6_VC );

		pLandingGearTB[2]->DefineMeshGroup( GetVCMeshIndex(), GRP_DS3_F6_VC );

		if (bHasMEDS)
		{
			pLandingGearArmDeployCover[0]->SetMouseRegion(AID_F6, 0, 0.054526f, 0.528985f, 0.125257f, 0.754980f);
			pLandingGearArmDeployCover[0]->SetMouseRegion(AID_F6, 1, 0.054526f, 0.528985f, 0.070585f, 0.754980f);
			pLandingGearArmDeployCover[0]->SetReference(_V(-0.92, 1.99996, 14.68735), _V(0, 0.965408, 0.260745));
		}
		else
		{
			pLandingGearArmDeployCover[0]->SetMouseRegion(AID_F6, 0, 0.055047f, 0.681387f, 0.125259f, 0.760543f);
			pLandingGearArmDeployCover[0]->SetMouseRegion(AID_F6, 1, 0.055047f, 0.681387f, 0.070949f, 0.760543f);
			pLandingGearArmDeployCover[0]->SetReference(_V(-0.918465, 2.054663, 14.701912), _V(0, 0.965408, 0.260745));
		}
		pLandingGearArmDeployCover[0]->DefineGroup( GRP_A5_COVER1_F6_VC );

		if (bHasMEDS)
		{
			pLandingGearArmDeployCover[1]->SetMouseRegion(AID_F6, 0, 0.145214f, 0.527563f, 0.213629f, 0.753547f);
			pLandingGearArmDeployCover[1]->SetMouseRegion(AID_F6, 1, 0.145214f, 0.527563f, 0.159221f, 0.652332f);
			pLandingGearArmDeployCover[1]->SetReference(_V(-0.87370, 1.99996, 14.68735), _V(0, 0.965408, 0.260745));
		}
		else
		{
			pLandingGearArmDeployCover[1]->SetMouseRegion(AID_F6, 0, 0.143043f, 0.681387f, 0.213269f, 0.760543f);
			pLandingGearArmDeployCover[1]->SetMouseRegion(AID_F6, 1, 0.143043f, 0.681387f, 0.158969f, 0.760543f);
			pLandingGearArmDeployCover[1]->SetReference(_V(-0.872168, 2.054663, 14.701912), _V(0, 0.965408, 0.260745));
		}
		pLandingGearArmDeployCover[1]->DefineGroup( GRP_A5_COVER2_F6_VC );

		pLandingGearArmDeploy[0]->SetStateOffset( 1, 0.0f, 0.488281f );
		pLandingGearArmDeploy[0]->SetDirection( push_dir );
		if (bHasMEDS) pLandingGearArmDeploy[0]->SetMouseRegion(AID_F6, 0.075215f, 0.560928f, 0.116564f, 0.730217f);
		else pLandingGearArmDeploy[0]->SetMouseRegion( AID_F6, 0.073839f, 0.690727f, 0.116178f, 0.750794f);
		pLandingGearArmDeploy[0]->DefineMeshGroup( GetVCMeshIndex(), GRP_A5_S1_F6_VC );

		pLandingGearArmDeploy[1]->SetStateOffset( 1, 0.0f, 0.488281f );
		pLandingGearArmDeploy[1]->SetDirection( push_dir );
		if (bHasMEDS) pLandingGearArmDeploy[1]->SetMouseRegion(AID_F6, 0.162630f, 0.559619f, 0.204250f, 0.726978f);
		else pLandingGearArmDeploy[1]->SetMouseRegion( AID_F6, 0.160635f, 0.690727f, 0.202732f, 0.750794f);
		pLandingGearArmDeploy[1]->DefineMeshGroup( GetVCMeshIndex(), GRP_A5_S2_F6_VC );

		pRCSCommand[0]->DefineMeshGroup( GetVCMeshIndex(), GRP_XDS1_R_F6_VC );
		pRCSCommand[0]->SetStateOffset( 1, 0.0f, 0.126953f );// L
		pRCSCommand[0]->SetStateOffset( 2, 0.139648f, 0.126953f );// R
		pRCSCommand[0]->SetStateOffset( 3, 0.139648f, 0.0f );// LR

		pRCSCommand[1]->DefineMeshGroup( GetVCMeshIndex(), GRP_XDS1_P_F6_VC );
		pRCSCommand[1]->SetStateOffset( 1, 0.0f, 0.126953f );// U
		pRCSCommand[1]->SetStateOffset( 2, 0.139648f, 0.126953f );// D
		pRCSCommand[1]->SetStateOffset( 3, 0.139648f, 0.0f );// UD

		pRCSCommand[2]->DefineMeshGroup( GetVCMeshIndex(), GRP_XDS1_Y_F6_VC );
		pRCSCommand[2]->SetStateOffset( 1, 0.0f, 0.126953f );// L
		pRCSCommand[2]->SetStateOffset( 2, 0.139648f, 0.126953f );// R
		pRCSCommand[2]->SetStateOffset( 3, 0.139648f, 0.0f );// LR

		pRangeSafeArm->DefineMeshGroup( GetVCMeshIndex(), GRP_XDS3_F6_VC );
		pRangeSafeArm->SetStateOffset( 1, 0.139648f, 0.0f );
		pRangeSafeArm->SetStateOffset( 2, 0.139648f, 0.0f );
		pRangeSafeArm->SetStateOffset( 3, 0.139648f, 0.0f );

		pAbort->SetStateOffset( 1, -0.139648f, 0.0f );
		pAbort->SetDirection( push_dir );
		if (bHasMEDS) pAbort->SetMouseRegion(AID_F6, 0.908141f, 0.214696f, 0.939683f, 0.348886f);
		else pAbort->SetMouseRegion( AID_F6, 0.931817f, 0.564081f, 0.965701f, 0.609725f);
		pAbort->DefineMeshGroup( GetVCMeshIndex(), GRP_A8_S2_F6_VC );

		pHUDMode->DefineGroup( GRP_HUDTEST_F6_VC );
		pHUDMode->SetInitialAnimState( 0.5 );
		pHUDMode->SetReference( _V( 0.7052, 2.4685, 14.5712 ), _V( 1, 0, 0 ) );
		pHUDMode->SetMouseRegion( AID_F6_HUD, 0.046968f, 0.392141f, 0.177257f, 0.644709f );

		pHUDBrightness->DefineGroup( GRP_HUDDIM_F6_VC );
		pHUDBrightness->SetInitialAnimState( 0.5 );
		pHUDBrightness->SetReference( _V( -0.6552, 2.4697, 14.5635 ), _V( 0.0, 0.275637, -0.961262 ) );
		pHUDBrightness->SetAngleRange( 180.0 );
		pHUDBrightness->SetMouseRegion( AID_F6_HUD, 0.401231f, 0.353931f, 0.605132f, 0.718589f );

		pHUDBright->DefineGroup( GRP_HUDBRT_F6_VC );
		pHUDBright->SetInitialAnimState( 0.5 );
		pHUDBright->SetReference( _V( 0.5978, 2.4679, 14.5712 ), _V( 1, 0, 0 ) );
		pHUDBright->SetMouseRegion( AID_F6_HUD, 0.814331f, 0.392763f, 0.946918f, 0.646512f );

		if (bHasMEDS)
		{
			pRDRALTM->DefineGroup(GRP_SWITCH_4_F6_VC);
			pRDRALTM->SetInitialAnimState(0.5);
			pRDRALTM->SetReference(_V(-0.771385, 1.99079, 14.6858), _V(1, 0, 0));
			pRDRALTM->SetMouseRegion(AID_F6, 0.324223f, 0.622842f, 0.371621f, 0.797419f);
		}
		else
		{
			DefineVCAnimations();
		}

		return;
	}

	// Register the mouse areas for the selected cockpit mesh.
	void PanelF6::RegisterVC()
	{
		AtlantisPanel::RegisterVC();
		VECTOR3 ofs = STS()->GetOrbiterCoGOffset() + VC_OFFSET;

		if (bHasMEDS)
		{
			oapiVCRegisterArea(AID_F6, PANEL_REDRAW_NEVER, PANEL_MOUSE_LBDOWN | PANEL_MOUSE_LBUP | PANEL_MOUSE_LBPRESSED);
			oapiVCSetAreaClickmode_Quadrilateral(AID_F6,
				_V(-0.9453, 2.0815, 14.7095) + ofs, _V(-0.4221, 2.0815, 14.7095) + ofs,
				_V(-0.9453, 1.9531, 14.6751) + ofs, _V(-0.4221, 1.9531, 14.6751) + ofs);

			oapiVCRegisterArea(AID_F6_MDU, PANEL_REDRAW_NEVER, PANEL_MOUSE_LBDOWN | PANEL_MOUSE_LBUP | PANEL_MOUSE_LBPRESSED);
			oapiVCSetAreaClickmode_Quadrilateral(AID_F6_MDU,
				_V(-0.9395, 2.3122, 14.7566) + ofs, _V(-0.4259, 2.3122, 14.7566) + ofs,
				_V(-0.9395, 2.0986, 14.6968) + ofs, _V(-0.4259, 2.0986, 14.6968) + ofs);
		}
		else
		{
			oapiVCRegisterArea(AID_F6, PANEL_REDRAW_NEVER, PANEL_MOUSE_LBDOWN | PANEL_MOUSE_LBUP | PANEL_MOUSE_LBPRESSED);
			oapiVCSetAreaClickmode_Quadrilateral(AID_F6,
				_V(-0.943685, 2.320348, 14.773584) + ofs, _V(-0.416913, 2.320348, 14.773584) + ofs,
				_V(-0.943685, 1.951079, 14.674603) + ofs, _V(-0.416913, 1.951079, 14.674603) + ofs);
		}

		//	oapiVCRegisterArea(AID_F6_MDU, PANEL_REDRAW_NEVER, PANEL_MOUSE_LBDOWN | PANEL_MOUSE_LBUP | PANEL_MOUSE_LBPRESSED);
		//	oapiVCSetAreaClickmode_Quadrilateral(AID_F6_MDU,
		//		_V(-0.9395, 2.3122, 15.4043) + ofs, _V(-0.4259, 2.3122, 15.4043) + ofs,
		//		_V(-0.9395, 2.0986, 15.4043) + ofs, _V(-0.4259, 2.0986, 15.4043) + ofs);
		//}

		oapiVCRegisterArea( AID_F6_HUD, PANEL_REDRAW_NEVER, PANEL_MOUSE_LBDOWN | PANEL_MOUSE_LBUP | PANEL_MOUSE_LBPRESSED );
		oapiVCSetAreaClickmode_Quadrilateral( AID_F6_HUD,
			_V( -0.7256, 2.5085, 14.5803 ) + ofs, _V( -0.5853, 2.5085, 14.5803 ) + ofs,
			_V( -0.7256, 2.4326, 14.5593 ) + ofs, _V( -0.5853, 2.4326, 14.5593 ) + ofs );

		return;
	}

	void PanelF6::Realize()
	{
		DiscreteBundle* pBundle;

		if (bHasMEDS)
		{
			pBundle = STS()->BundleManager()->CreateBundle("DDU_POWER", 16);
			pFltCntlrPower->ConnectPort(1, pBundle, 2);

		}

		pBundle = STS()->BundleManager()->CreateBundle("ADI_Switches_F6_F8", 12);
		pADIAttitude->ConnectPort( 0, pBundle, 0 );// REF
		pADIAttitude->ConnectPort( 2, pBundle, 1 );// INRTL
		pADIError->ConnectPort( 0, pBundle, 2 );// LOW
		pADIError->ConnectPort( 2, pBundle, 3 );// HIGH
		pADIRate->ConnectPort( 0, pBundle, 4 );// LOW
		pADIRate->ConnectPort( 2, pBundle, 5 );// HIGH

		pBundle = STS()->BundleManager()->CreateBundle( "LANDING_GEAR", 16 );
		pLandingGearArmDeploy[0]->ConnectPushButton( pBundle, 0 );// arm pb
		pLandingGearArmDeploy[1]->ConnectPushButton( pBundle, 2 );// dn pb
		pLandingGearTB[0]->SetInput( 0, pBundle, 5, TB_UP );
		pLandingGearTB[0]->SetInput( 1, pBundle, 6, TB_DN );
		pLandingGearTB[1]->SetInput( 0, pBundle, 7, TB_UP );
		pLandingGearTB[1]->SetInput( 1, pBundle, 8, TB_DN );
		pLandingGearTB[2]->SetInput( 0, pBundle, 9, TB_UP );
		pLandingGearTB[2]->SetInput( 1, pBundle, 10, TB_DN );

		pBundle = STS()->BundleManager()->CreateBundle( "ACA1_4", 16 );
		pAbort->ConnectLight( 0, pBundle, 13 );

		pBundle = STS()->BundleManager()->CreateBundle( "ACA1_5", 16 );
		pRangeSafeArm->ConnectLight( 0, pBundle, 5 );
		pRangeSafeArm->ConnectLight( 1, pBundle, 13 );

		pBundle = STS()->BundleManager()->CreateBundle( "ACA2_3", 16 );
		pRCSCommand[0]->ConnectLight( 0, pBundle, 1 );
		pRCSCommand[0]->ConnectLight( 2, pBundle, 5 );
		pRCSCommand[1]->ConnectLight( 0, pBundle, 9 );
		pRCSCommand[1]->ConnectLight( 2, pBundle, 13 );

		pBundle = STS()->BundleManager()->CreateBundle( "ACA2_4", 16 );
		pRCSCommand[2]->ConnectLight( 0, pBundle, 1 );
		pRCSCommand[2]->ConnectLight( 2, pBundle, 5 );
		pAbort->ConnectLight( 1, pBundle, 13 );

		pBundle = STS()->BundleManager()->CreateBundle( "ACA2_5", 16 );
		pRangeSafeArm->ConnectLight( 2, pBundle, 13 );

		pBundle = STS()->BundleManager()->CreateBundle( "ACA3_3", 16 );
		pRCSCommand[0]->ConnectLight( 1, pBundle, 1 );
		pRCSCommand[0]->ConnectLight( 3, pBundle, 5 );
		pRCSCommand[1]->ConnectLight( 1, pBundle, 9 );
		pRCSCommand[1]->ConnectLight( 3, pBundle, 13 );

		pBundle = STS()->BundleManager()->CreateBundle( "ACA3_4", 16 );
		pRCSCommand[2]->ConnectLight( 1, pBundle, 1 );
		pRCSCommand[2]->ConnectLight( 3, pBundle, 5 );
		pLandingGearArmDeploy[0]->ConnectLight( 0, pBundle, 13 );// arm light

		pBundle = STS()->BundleManager()->CreateBundle( "ACA3_5", 16 );
		pLandingGearArmDeploy[1]->ConnectLight( 0, pBundle, 1 );// dn light
		pRangeSafeArm->ConnectLight( 1, pBundle, 13 );

		pBundle = STS()->BundleManager()->CreateBundle( "HUD_SWITCHES", 16 );
		// power cdr
		pHUDMode->ConnectPort( 0, pBundle, 1 );// mode dclt cdr
		// TODO mode norm cdr
		pHUDMode->ConnectPort( 2, pBundle, 3 );// mode test cdr
		pHUDBrightness->Connect( pBundle, 4 );// brightness cdr
		pHUDBright->ConnectPort( 0, pBundle, 5 );// bright man night cdr
		// TODO bright auto cdr
		pHUDBright->ConnectPort( 2, pBundle, 7 );// bright man day cdr

		if (bHasMEDS)
		{
			pBundle = STS()->BundleManager()->CreateBundle("RDRALTM", 16);
			pRDRALTM->ConnectPort(1, pBundle, 0);// CDR RDR ALTM
		}

		AtlantisPanel::Realize();
	}

	void PanelF6::DefineVCAnimations()
	{
		// MCDS ADI animation axes and panel tilt.
		const double P1_3_TILT = 15.52 * RAD;
		// Gimbal axes and needle travel vectors in panel coordinates.
		const VECTOR3 fdairollaxis = { -0.00, sin(P1_3_TILT), -cos(P1_3_TILT) };
		const VECTOR3 fdaiyawvaxis = { -0.00, sin(P1_3_TILT + (90.0 * RAD)), -cos(P1_3_TILT + (90.0 * RAD)) };
		const VECTOR3 needlexvector = { 0.00, 0.05 * cos(P1_3_TILT), 0.05 * sin(P1_3_TILT) };
		const VECTOR3 needleyvector = { 0.05, 0, 0 };
		const VECTOR3 ratexvector = { 0.00, 0.064 * cos(P1_3_TILT), 0.064 * sin(P1_3_TILT) };
		const VECTOR3 rateyvector = { 0.064, 0, 0 };
		const VECTOR3 FDAI_PIVOT_L = { -0.617523, 2.212802, 14.805983 }; // L FDAI Pivot Point

		// ADI ball: nested roll, yaw and pitch gimbals.
		static UINT meshgroup_Fdai1_L = { 44 }; // Roll gimbal meshgroup (includes roll indicator)
		static UINT meshgroup_Fdai2_L = { 45 };  // Pitch gimbal meshgroup (visible ball)
		static UINT meshgroup_Fdai3_L = { 46 }; // Yaw gimbal meshgroup
		static MGROUP_ROTATE mgt_FDAIRoll_L(GetVCMeshIndex(), &meshgroup_Fdai1_L, 1, FDAI_PIVOT_L, fdairollaxis, (float)(RAD * 360));
		static MGROUP_ROTATE mgt_FDAIPitch_L(GetVCMeshIndex(), &meshgroup_Fdai2_L, 1, FDAI_PIVOT_L, _V(-1, 0, 0), (float)(RAD * 360));
		static MGROUP_ROTATE mgt_FDAIYaw_L(GetVCMeshIndex(), &meshgroup_Fdai3_L, 1, FDAI_PIVOT_L, fdaiyawvaxis, (float)(RAD * 360));
		anim_adiR = STS()->CreateAnimation(0.0);
		anim_adiP = STS()->CreateAnimation(0.0);
		anim_adiY = STS()->CreateAnimation(0.0);
		ach_ADIroll = STS()->AddAnimationComponent(anim_adiR, 0.0f, 1.0f, &mgt_FDAIRoll_L);
		ach_ADIyaw = STS()->AddAnimationComponent(anim_adiY, 0.0f, 1.0f, &mgt_FDAIYaw_L, ach_ADIroll);
		ach_ADIpitch = STS()->AddAnimationComponent(anim_adiP, 0.0f, 1.0f, &mgt_FDAIPitch_L, ach_ADIyaw);

		// ADI rate needle animations (midpoint is zero).
		static UINT needle_RollRateCDR_group[1] = { 51 };
		static UINT needle_PitchRateCDR_group[1] = { 50 };
		static UINT needle_YawRateCDR_group[1] = { 52 };
		mgr_needle_RollRateCDR = new MGROUP_TRANSLATE(GetVCMeshIndex(), needle_RollRateCDR_group, 1, _V(0.030845, 0, 0) * 2);
		mgr_needle_PitchRateCDR = new MGROUP_TRANSLATE(GetVCMeshIndex(), needle_PitchRateCDR_group, 1, _V(0, -0.029832, -0.008284) * 2);
		mgr_needle_YawRateCDR = new MGROUP_TRANSLATE(GetVCMeshIndex(), needle_YawRateCDR_group, 1, _V(0.030845, 0, 0) * 2);

		anim_needle_RollRateCDR = STS()->CreateAnimation(0.5);
		STS()->AddAnimationComponent(anim_needle_RollRateCDR, 0, 1, mgr_needle_RollRateCDR);

		anim_needle_PitchRateCDR = STS()->CreateAnimation(0.5);
		STS()->AddAnimationComponent(anim_needle_PitchRateCDR, 0, 1, mgr_needle_PitchRateCDR);

		anim_needle_YawRateCDR = STS()->CreateAnimation(0.5);
		STS()->AddAnimationComponent(anim_needle_YawRateCDR, 0, 1, mgr_needle_YawRateCDR);

		// ADI error needle animations (midpoint is zero).
		static UINT needle_RollErrorCDR_group[1] = { 53 };
		static UINT needle_PitchErrorCDR_group[1] = { 49 };
		static UINT needle_YawErrorCDR_group[1] = { 54 };
		mgr_needle_RollErrorCDR = new MGROUP_TRANSLATE(GetVCMeshIndex(), needle_RollErrorCDR_group, 1, _V(-0.021349, 0, 0) * 2);
		mgr_needle_PitchErrorCDR = new MGROUP_TRANSLATE(GetVCMeshIndex(), needle_PitchErrorCDR_group, 1, _V(0, 0.020215, 0.005614) * 2);
		mgr_needle_YawErrorCDR = new MGROUP_TRANSLATE(GetVCMeshIndex(), needle_YawErrorCDR_group, 1, _V(-0.021349, 0, 0) * 2);

		anim_needle_RollErrorCDR = STS()->CreateAnimation(0.5);
		STS()->AddAnimationComponent(anim_needle_RollErrorCDR, 0, 1, mgr_needle_RollErrorCDR);

		anim_needle_PitchErrorCDR = STS()->CreateAnimation(0.5);
		STS()->AddAnimationComponent(anim_needle_PitchErrorCDR, 0, 1, mgr_needle_PitchErrorCDR);

		anim_needle_YawErrorCDR = STS()->CreateAnimation(0.5);
		STS()->AddAnimationComponent(anim_needle_YawErrorCDR, 0, 1, mgr_needle_YawErrorCDR);

		// AMI angle-of-attack pointer.
		static UINT needle_alpha[1] = { 85 };
		mgr_needle_alpha = new MGROUP_TRANSLATE(GetVCMeshIndex(), needle_alpha, 1, _V(0, 0.096065816689, 0.025741284540));
		anim_needle_alpha = STS()->CreateAnimation(0.0);
		STS()->AddAnimationComponent(anim_needle_alpha, 0, 1, mgr_needle_alpha);

		// AVVI altitude acceleration pointer.
		static UINT needle_alt[1] = { 87 };
		// ALT ACCEL: +/-13.3 ft/s^2 mechanical range, 6.67 ft/s^2 per inch (SCOM).
		mgr_needle_alt = new MGROUP_TRANSLATE(GetVCMeshIndex(), needle_alt, 1,
			_V(0, 0.965927, 0.258814) * (2.0 * 13.3 * 0.0254 / 6.67));
		anim_needle_alt = STS()->CreateAnimation(0.5);
		STS()->AddAnimationComponent(anim_needle_alt, 0, 1, mgr_needle_alt);

		// HSI compass card and pointer animations.
		static UINT compass_card[1] = { 58};
		mgr_compass_card = new MGROUP_ROTATE(GetVCMeshIndex(), compass_card, 1, _V(-0.617860, 2.060758, 14.703392), _V(0.000000, -0.258858, 0.965914), (float)(RAD * 360));
		anim_compass_card = STS()->CreateAnimation(0.0);
		ach_compass_card = STS()->AddAnimationComponent(anim_compass_card, 0, 1, mgr_compass_card);

		// Course pointer assembly, including the CDI flag.
		static UINT course_pointer[5] = {59, 60, 62, 63, 98}; // CDI flag rotates with the course assembly
		mgr_course_pointer = new MGROUP_ROTATE(GetVCMeshIndex(), course_pointer, 5, _V(-0.617860, 2.060758, 14.703392), _V(0.000000, -0.258858, 0.965914), (float)(RAD * 360));
		anim_course_pointer = STS()->CreateAnimation(0.0);
		ach_course_pointer = STS()->AddAnimationComponent(anim_course_pointer, 0, 1, mgr_course_pointer);

		// CDI lateral travel is relative to the rotating course pointer.
		static UINT hsi_cdi[1] = { 61 };
		mgr_hsi_cdi = new MGROUP_TRANSLATE(GetVCMeshIndex(), hsi_cdi, 1, _V(-0.015733, 0.0, 0.0) * 2);
		anim_hsi_cdi = STS()->CreateAnimation(0.5);
		ach_hsi_cdi = STS()->AddAnimationComponent(anim_hsi_cdi, 0, 1, mgr_hsi_cdi, ach_course_pointer);

		// Primary bearing pointer.
		static UINT primary_bearing[2] = { 68, 72 };
		mgr_primary_bearing = new MGROUP_ROTATE(GetVCMeshIndex(), primary_bearing, 2, _V(-0.617860, 2.060758, 14.703392), _V(0.000000, 0.258858, -0.965914), (float)(RAD * 360));
		anim_primary_bearing = STS()->CreateAnimation(0.0);
		STS()->AddAnimationComponent(anim_primary_bearing, 0, 1, mgr_primary_bearing);

		// Secondary bearing pointer.
		static UINT secondary_bearing[2] = { 69, 71 };
		mgr_secondary_bearing = new MGROUP_ROTATE(GetVCMeshIndex(), secondary_bearing, 2, _V(-0.617860, 2.060758, 14.703392), _V(0.000000, 0.258858, -0.965914), (float)(RAD * 360));
		anim_secondary_bearing = STS()->CreateAnimation(0.0);
		STS()->AddAnimationComponent(anim_secondary_bearing, 0, 1, mgr_secondary_bearing);

		// Glide-slope needle vertical travel.
		static UINT needle_gs[1] = { 89 };
		mgr_needle_gs = new MGROUP_TRANSLATE(GetVCMeshIndex(), needle_gs, 1, _V(0.0, -0.022808, -0.006334) * 2);
		anim_needle_gs = STS()->CreateAnimation(0.5);
		STS()->AddAnimationComponent(anim_needle_gs, 0, 1, mgr_needle_gs);
	}

	void PanelF6::OnPreStep(double simt, double simdt, double mjd)
	{
		if (!bHasMEDS)
		{
			// Initialize or retain the displayed positions before processing live data.
			const int MM = STS()->GetGPCMajorMode();
			pTapeState->SetMode(MM, simdt);
			pHSIState->BeginStep(MM);

			// Display availability by major mode (PASS User's Guide OI-20, Table 4.7-1).
			const bool ascentTapes = MM == 102 || MM == 103 || MM == 601;
			const bool ascent = MM == 101 || ascentTapes;
			const bool entry = MM == 304 || MM == 602;
			const bool terminal = MM == 305 || MM == 603;
			const bool entryPhase = entry || terminal;
			const bool flightTapes = ascentTapes || entryPhase;
			const bool avviActive = MM == 101 || flightTapes;
			const bool hsiActive = ascent || entryPhase;
			auto* idp = pCDR1->GetIDP();
			const bool terminalWOW = terminal && idp->GetWOW();
			const bool visualAvailable = STS()->Get_vis() && hF6_dev;

			// Common attitude and Earth-relative velocity inputs (velocity in ft/s).
			const double yaw = STS()->GetYaw();
			const double sideslip = STS()->GetSlipAngle();
			VECTOR3 vel;
			STS()->GetGroundspeedVector(FRAME_HORIZON, vel);
			vel *= MPS2FPS;

			// Earth-centered inertial velocity, shared by the HSI and AMI.
			VECTOR3 inertialVelocity = _V(0, 0, 0);
			if (ascentTapes) STS()->GetRelativeVel(STS()->GetSurfaceRef(), inertialVelocity);

			// ADI ball: local attitude, using sideslip as the non-entry yaw proxy.
			double attRoll = STS()->GetBank();
			double attPitch = STS()->GetPitch();
			double attYaw = sideslip;

			if (cos(attRoll) < 0) attYaw = -attYaw;
			if (cos(attYaw) < 0) attRoll = -attRoll;

			auto normalizeAngle = [](double angle)
			{
				if (angle >= PI2) angle -= PI2;
				if (angle < 0) angle += PI2;
				return angle;
			};
			attRoll = normalizeAngle(attRoll);
			attPitch = normalizeAngle(attPitch);
			attYaw = entryPhase ? 0.0 : normalizeAngle(attYaw);

			STS()->SetAnimation(anim_adiR, attRoll / 360.0 * DEG);
			STS()->SetAnimation(anim_adiP, attPitch / 360.0 * DEG);
			STS()->SetAnimation(anim_adiY, attYaw / 360.0 * DEG);

			// ADI rate needles: Aerojet DAP display rates during entry/TAEM; vessel rates otherwise.
			VECTOR3 adiRates;
			if (entryPhase) adiRates = idp->GetRates();
			else
			{
				STS()->GetAngularVel(adiRates); // x = pitch, y = yaw, z = roll
				adiRates *= DEG;
				adiRates.z = -adiRates.z;
				adiRates.x = -adiRates.x;
			}
			// Convert a signed full-scale deflection to a centered animation position.
			auto needlePosition = [](double value, double scale)
			{
				return max(0.0, min(1.0, 0.5 + value / (2.0 * scale)));
			};
			// Use the CDR2 IDP for the commander ADI rate/error switch selections.
			auto* adiIDP = pCDR2->GetIDP();
			const int adirate = adiIDP->GetADIRate();
			const double maxRate = (adirate == 1) ? 5.0 : (adirate == 2) ? 10.0 : 1.0;

			STS()->SetAnimation(anim_needle_RollRateCDR, needlePosition(adiRates.z, maxRate));
			STS()->SetAnimation(anim_needle_PitchRateCDR, needlePosition(-adiRates.x, maxRate));
			STS()->SetAnimation(anim_needle_YawRateCDR, needlePosition(adiRates.y, maxRate));

			// ADI error needles: select the active DAP error source by major mode.
			VECTOR3 atterr = _V(0, 0, 0);
			if (ascent) atterr = idp->GetAttitudeErrors_AscentDAP();
			else if (entryPhase) atterr = idp->GetAttitudeErrors_AerojetDAP();
			else
			{
				switch (MM)
				{
				case 104:
				case 105:
				case 106:
				case 201:
				case 202:
				case 801:
				case 301:
				case 302:
				case 303:
					atterr = idp->GetAttitudeCommandErrors();
					break;
				default:
					break;
				}
			}

			const int adierr = adiIDP->GetADIError();
			const double angularErrorScale = (adierr == 1) ? 5.0 : (adierr == 2) ? 10.0 : 1.0;
			double rollErrorScale = angularErrorScale;
			double pitchErrorScale = angularErrorScale;
			double yawErrorScale = angularErrorScale;
			double pitchError = atterr.x;
			// Entry, TAEM and rollout error scales differ from angular error scales (SCOM 2.7-7).
			if (entryPhase)
			{
				yawErrorScale = 2.5;
				if (terminalWOW)
				{
					rollErrorScale = (adierr == 2) ? 20.0 : angularErrorScale;
					// Existing AerojetDAP pitch output is the slapdown rate error.
				}
				else
				{
					rollErrorScale = (adierr == 0) ? 10.0 : 25.0;
					if (terminal)
					{
						pitchError = idp->GetNZError();
						pitchErrorScale = (adierr == 0) ? 0.5 : 1.25;
					}
					// MM602 alpha/NZ transition remains unimplemented in the DAP.
				}
			}

			STS()->SetAnimation(anim_needle_RollErrorCDR, needlePosition(atterr.z, rollErrorScale));
			STS()->SetAnimation(anim_needle_PitchErrorCDR, needlePosition(-pitchError, pitchErrorScale));
			STS()->SetAnimation(anim_needle_YawErrorCDR, needlePosition(atterr.y, yawErrorScale));

			// HSI navigation: prepare heading, course, bearing, range and deviation targets.
			bool brgValid = false;
			bool inertialBearingValid = false;
			double inertialBearing = 0.0;
			bool gsValid = false;
			bool commonBearing = false;
			double hsiheading = 0.0;
			double coursePointer = 0.0;
			double deviation = 0.5;
			double primaryRange = -1.0;
			double secondaryRange = -1.0;
			const double gsScale = terminal ? idp->GetGlideSlopeDeviationScale() : 0.0;

			// CDI calibration: map deviation to the mesh's two dots per side.
			// The inner dot is 53.8% of center-to-outer-dot travel.
			auto getCDIPosition = [](double angle, double fullScale) -> double
			{
				if (!std::isfinite(angle)) return angle;
				constexpr double innerDot = 0.538;
				const double dots = min(2.0, 2.0 * fabs(angle) / fullScale);
				const double travel = (dots <= 1.0) ? dots * innerDot :
					innerDot + (dots - 1.0) * (1.0 - innerDot);
				return 0.5 + std::copysign(0.5 * travel, angle);
			};
			// JSC-10559, Table 3.1-II: ascent CDI sensitivity is 2.5 deg/dot.
			auto getAscentCDI = [&]() -> double
			{
				// The estimated sideslip has no meaning at negligible relative speed.
				const double speed = length(vel);
				if (!std::isfinite(speed)) return speed;
				if (speed <= 1.0) return 0.5;
				return getCDIPosition(sideslip * DEG, 5.0);
			};
			// Transform Earth-centered inertial velocity to a body-relative HSI bearing
			// using the same horizon transformation as AerojetDAP.
			if (ascentTapes)
			{
				VECTOR3 globalPos, localVel, horizonVel;
				STS()->GetGlobalPos(globalPos);
				STS()->Global2Local(globalPos + inertialVelocity, localVel);
				STS()->HorizonRot(localVel, horizonVel);
				if (std::isfinite(horizonVel.x) && std::isfinite(horizonVel.z) &&
					horizonVel.x * horizonVel.x + horizonVel.z * horizonVel.z > 1.0)
				{
					inertialBearing = atan2(horizonVel.x, horizonVel.z) - yaw;
					inertialBearingValid = true;
				}
			}

			if (ascent)
			{
				// Ascent: target-plane compass reference, Earth-relative course and sideslip CDI.
				hsiheading = yaw - idp->GetTargetPlaneHeading();
				// Earth-relative velocity heading is undefined at negligible horizontal speed.
				if (vel.x * vel.x + vel.z * vel.z > 1.0)
					coursePointer = yaw - atan2(vel.x, vel.z);
				deviation = getAscentCDI();
				// FSSR Fig. 3.14.2-2: the intentionally undriven primary
				// bearing does not cause a BRG flag during nominal ascent.
				brgValid = MM != 601 && (MM == 101 || inertialBearingValid);
			}
			else if (entry || terminal)
			{
				// Entry uses ground track; TAEM/A-L uses body X-axis heading (SCOM 2.7-12).
				// SSV uses true north for runway navigation.
				hsiheading = terminal ? yaw : atan2(vel.x, vel.z);
				coursePointer = hsiheading - idp->GetSelectedRunwayHeading() * RAD;
				primaryRange = idp->GetSelectedRunwayRange();
				// Common runway bearings in entry/approach; use HAC range in MM305 TAEM.
				commonBearing = entry || gsScale == 1000.0;
				if (commonBearing) secondaryRange = primaryRange;
				else if (MM == 305) secondaryRange = idp->GetHACCRange();
				brgValid = idp->GetPrimaryBearingType() != 0 &&
					(commonBearing || idp->GetSecondaryBearingType() != 0);
				if (terminal)
				{
					deviation = getCDIPosition(idp->GetCourseDeviation(), commonBearing ? 2.5 : 10.0);
					gsValid = gsScale > 0.0 && (!commonBearing || !idp->GetGSFlag());
				}
			}

			// HSI flags: use original mesh UVs for visible flags and blank artwork otherwise.
			auto setHSIFlag = [&](DWORD group, bool visible)
			{
				if (!visualAvailable) return;
				MESHGROUP* mesh = oapiMeshGroup(GetVCMeshHandle(), group);
				if (!mesh || mesh->nVtx != 10) return;
				NTVERTEX vtx[10];
				WORD idx[10];
				for (DWORD i = 0; i < 10; ++i)
				{
					idx[i] = static_cast<WORD>(i);
					vtx[i] = mesh->Vtx[i];
					if (!visible)
					{
						// Sample the blank HSI face colour instead of hiding geometry.
						vtx[i].tu = 350.5f / 1024.0f;
						vtx[i].tv = 600.5f / 1024.0f;
					}
				}
				GROUPEDITSPEC edit = {};
				edit.flags = GRPEDIT_VTXTEX;
				edit.nVtx = 10;
				edit.Vtx = vtx;
				edit.vIdx = idx;
				oapiEditMeshGroup(hF6_dev, group, &edit);
			};
			// MCDS simplification: OFF indicates that this major mode does not
			// support the HSI, rather than physical instrument power loss.
			setHSIFlag(67, !hsiActive);
			setHSIFlag(57, !brgValid);
			setHSIFlag(64, !gsValid);
			// CDI validity is independent of BRG/GS (FSSR Fig. 3.14.2-2; JSC-23266 Table 2-V).
			// SSV lacks a separate CDI validity bit; use mode availability and a finite deviation.
			const bool cdiValid = hsiActive && std::isfinite(deviation);
			// Hide the GS pointer when guidance is invalid, including approach below 1500 ft
			// (SCOM 2.7; the approach validity flag is supplied by the IDP).
			if (visualAvailable)
			{
				GROUPEDITSPEC edit = {};
				edit.flags = (hsiActive && gsValid) ? GRPEDIT_DELUSERFLAG : GRPEDIT_ADDUSERFLAG;
				edit.UsrFlag = 3;
				oapiEditMeshGroup(hF6_dev, 89, &edit);
				edit.flags = cdiValid ? GRPEDIT_ADDUSERFLAG : GRPEDIT_DELUSERFLAG;
				oapiEditMeshGroup(hF6_dev, 98, &edit);
			}

			// HSI range counters: update digits even when the VC is not visible.
			using HS = MCDSHSIState;
			// Fine range uses Earth-relative velocity (VE), in ft/s.
			const bool fineRange = terminal && idp->GetVrel() <= 6000.0;
			const int primaryMiles = pHSIState->Range(HS::PRI_MILES, brgValid ? primaryRange : -1.0, fineRange);
			const int secondaryMiles = pHSIState->Range(HS::SEC_MILES, brgValid ? secondaryRange : -1.0, fineRange);

			// Map range digits to the texture atlas; use the original barberpole when invalid.
			if (visualAvailable)
			{
				auto updateHSIRange = [&](DWORD group, int miles)
				{
					MESHGROUP* mesh = oapiMeshGroup(GetVCMeshHandle(), group);
					if (!mesh || mesh->nVtx != 40) return;
					NTVERTEX vtx[40] = {};
					WORD idx[40];
					const bool valid = miles >= 0;
					const int divisor[4] = {1000, 1, 10, 100}; // mesh digit order
					for (DWORD i = 0; i < 40; ++i)
					{
						idx[i] = static_cast<WORD>(i);
						vtx[i] = mesh->Vtx[i];
						if (valid)
						{
							const int digit = (miles / divisor[i / 10]) % 10;
							const float u = (vtx[i].tu - 0.0986375585f) / 0.0312400237f;
							const float v = (vtx[i].tv - 0.5263720751f) / 0.0410057902f;
							vtx[i].tu = (384.0f + digit * 48.0f + 8.0f + u * 32.0f) / 1024.0f;
							vtx[i].tv = (640.0f + 11.0f + v * 42.0f) / 1024.0f;
						}
					}
					GROUPEDITSPEC edit = {};
					edit.flags = GRPEDIT_VTXTEX;
					edit.nVtx = 40;
					edit.Vtx = vtx;
					edit.vIdx = idx;
					oapiEditMeshGroup(hF6_dev, group, &edit);
				};

				updateHSIRange(70, primaryMiles);
				updateHSIRange(73, secondaryMiles);
			}

			// HSI servo targets: retain actual positions and limit motion in MCDSHSIState.
			if (hsiActive)
			{
				pHSIState->Drive(HS::HEADING, normalizeAngle(hsiheading) / PI2, simdt);
				pHSIState->Drive(HS::COURSE, normalizeAngle(coursePointer) / PI2, simdt);
				if (cdiValid) pHSIState->Drive(HS::CDI, deviation, simdt);

				// Nominal ascent does not drive the stationary primary bearing.
				if (entryPhase && brgValid)
				{
					double primaryBearing = idp->GetPrimaryBearing() * RAD;
					// The MEDS SOP reports WP2 bearing relative to the runway
					// axis in A/L; convert it to the HSI case (body heading).
					if (terminal && commonBearing)
						primaryBearing = std::remainder(primaryBearing - coursePointer, PI2);
					pHSIState->Drive(HS::PRIMARY, normalizeAngle(primaryBearing) / PI2, simdt);
					const double secondaryBearing = commonBearing ? primaryBearing : idp->GetSecondaryBearing() * RAD;
					pHSIState->Drive(HS::SECONDARY, normalizeAngle(secondaryBearing) / PI2, simdt);
				}
				else if (inertialBearingValid)
					pHSIState->Drive(HS::SECONDARY, normalizeAngle(inertialBearing) / PI2, simdt);

				// Park the concealed GS needle at the upper end of its travel.
				if (gsValid)
					pHSIState->Drive(HS::GS, (gsScale - idp->GetGlideSlopeDeviation()) / (gsScale * 2), simdt);
				else
					pHSIState->Drive(HS::GS, 0.0, simdt);
			}
			ApplyHSIPositions();

			// AMI/AVVI acceleration source: 10 units per g for load factor,
			// or ft/s^2 for drag acceleration, depending on flight phase.
			auto getVehicleAcceleration = [&](double& acceleration) -> bool
			{
				// Orbiter physics proxy for the PASS acceleration output.
				const double mass = STS()->GetMass();
				if (mass <= 0.0) return false;
				const double standardGravity = 9.80665;
				if (ascentTapes)
				{
					VECTOR3 force, weight;
					STS()->GetForceVector(force);
					STS()->GetWeightVector(weight);
					acceleration = length(force - weight) * 10.0 / (mass * standardGravity);
				}
				else if (MM == 602 || (terminal && !terminalWOW))
				{
					VECTOR3 lift, drag;
					STS()->GetLiftVector(lift);
					STS()->GetDragVector(drag);
					acceleration = (lift.y + drag.y) * 10.0 / (mass * standardGravity);
				}
				else
				{
					// Drag magnitude, consistent with Entry_UPP; rollout remains a proxy.
					VECTOR3 drag;
					STS()->GetDragVector(drag);
					acceleration = -length(drag) * MPS2FPS / mass;
				}
				return std::isfinite(acceleration);
			};
			double vehicleAcceleration = 0.0;
			const bool accelValid = flightTapes && getVehicleAcceleration(vehicleAcceleration);

			// Tape OFF flags indicate unavailable data rather than simulated power loss.
			// ALT ACCEL and RDR ALT are not computed in ascent (PASS 4.7.4).
			double radarAltitude = 0.0;
			// Use the selected commander radar altimeter data; the IDP checks validity and range.
			const bool radarActive = terminal && idp->GetRadarAltitude(true, radarAltitude);
			if (visualAvailable)
			{
				const bool tapeValid[] = { flightTapes, accelValid, flightTapes, flightTapes,
					entryPhase, avviActive, avviActive, radarActive };
				for (DWORD i = 0; i < 8; ++i)
				{
					GROUPEDITSPEC edit = {};
					edit.flags = tapeValid[i] ? GRPEDIT_ADDUSERFLAG : GRPEDIT_DELUSERFLAG;
					edit.UsrFlag = 3;
					oapiEditMeshGroup(hF6_dev, 90 + i, &edit);
				}
			}

			// Tape command timing: sample at the source rates and command at 12.5 Hz (FSSR 3.15).
			using TS = MCDSTapeState;
			const bool tapeGround = terminal && STS()->GroundContact();
			// M/VEL reference (TD358A 6-19): Earth-relative in MM102, inertial in MM103
			// and pre-PPA MM601. SSV uses airspeed for the non-inertial reference
			// and retains inertial velocity throughout MM601 because PPA is not implemented.
			const bool inertialMVEL = MM == 103 || MM == 601;
			const double speed = inertialMVEL ? length(inertialVelocity) * MPS2FPS :
				(flightTapes ? STS()->GetAirspeed() * MPS2FPS : 0.0);
			// Switch from Mach to velocity in thousands of ft/s above 2500 ft/s.
			const bool velocityScale = speed > 2500.0;
			pTapeState->BeginCommands(simt, MM, tapeGround, terminalWOW, velocityScale);
			constexpr double fastPeriod = 0.160;
			if (flightTapes)
			{
				// AMI: angle of attack, Mach/velocity and equivalent airspeed.
				const double alpha = pTapeState->Command(TS::ALPHA, STS()->GetAOA() * DEG, fastPeriod);
				const double mv = pTapeState->Command(TS::MVEL, velocityScale ? speed / 1000.0 : STS()->GetMachNumber(), fastPeriod);
				const double eas = pTapeState->Command(TS::EAS, tapeGround ? length(vel) / 1.687809857 : sqrt(max(0.0, STS()->GetDynPressure() * PA2PSF)) * 17.18, 1.0 / 1.04);
				pTapeState->Drive(TS::ALPHA, max(-18.0, min(60.0, alpha)), simdt, 0.10, true);
				pTapeState->Drive(TS::MVEL, TS::MachOffset(max(0.0, min(27.0, mv))), simdt, 0.10, true);
				pTapeState->Drive(TS::EAS, TS::EASOffset(max(0.0, min(500.0, eas))), simdt, 0.50, true);
			}
			// ACCEL: preserve the last displayed position if acceleration is invalid.
			const double accel = pTapeState->Command(TS::ACCEL, accelValid ? vehicleAcceleration : std::numeric_limits<double>::quiet_NaN(), fastPeriod);
			if (accelValid)
				pTapeState->Drive(TS::ACCEL, TS::AccelOffset(max(-50.0, min(100.0, accel))), simdt, 0.25, true);
			if (flightTapes)
			{
				// AVVI: altitude rate and altitude; use DAP altitude during entry/TAEM.
				const double hdot = pTapeState->Command(TS::ALT_RATE, vel.y, fastPeriod);
				const double alt = pTapeState->Command(TS::ALT, entryPhase ? idp->GetAltitude() : STS()->GetAltitude() * MPS2FPS, fastPeriod);
				const double maxAltitude = 165.0 * (1852.0 / 0.3048);
				pTapeState->Drive(TS::ALT_RATE, TS::AltRateOffset(max(-2940.0, min(2940.0, hdot))), simdt, 0.15, true);
				pTapeState->Drive(TS::ALT, TS::AltitudeOffset(max(-1100.0, min(maxAltitude, alt))), simdt, 0.10, true);
			}
			if (entryPhase)
			{
				// Vertical acceleration from the Aerojet DAP, limited to the display range.
				const double vacc = pTapeState->Command(TS::ALT_ACCEL, idp->GetVacc(), fastPeriod);
				pTapeState->Drive(TS::ALT_ACCEL, TS::AltAccelPosition(max(-12.75, min(12.75, vacc))), simdt, 0.15, true);
			}
			if (radarActive)
			{
				// Radar altitude: sample directly; first-order hold is not established.
				const double radar = pTapeState->Command(TS::RDR_ALT, radarAltitude, 0.080, false);
				pTapeState->Drive(TS::RDR_ALT, TS::RadarOffset(max(0.0, min(9000.0, radar))), simdt, 0.0, true);
			}

			ApplyTapePositions();
		}
	}

	// Apply retained HSI servo positions to the mesh animations.
	void PanelF6::ApplyHSIPositions()
	{
		using HS = MCDSHSIState;
		if (anim_compass_card != (UINT)-1) STS()->SetAnimation(anim_compass_card, pHSIState->Get(HS::HEADING));
		if (anim_course_pointer != (UINT)-1) STS()->SetAnimation(anim_course_pointer, pHSIState->Get(HS::COURSE));
		if (anim_hsi_cdi != (UINT)-1) STS()->SetAnimation(anim_hsi_cdi, pHSIState->Get(HS::CDI));
		if (anim_primary_bearing != (UINT)-1) STS()->SetAnimation(anim_primary_bearing, pHSIState->Get(HS::PRIMARY));
		if (anim_secondary_bearing != (UINT)-1) STS()->SetAnimation(anim_secondary_bearing, pHSIState->Get(HS::SECONDARY));
		if (anim_needle_gs != (UINT)-1) STS()->SetAnimation(anim_needle_gs, pHSIState->Get(HS::GS));
	}

	// Apply retained tape offsets and the two linear pointer animations.
	void PanelF6::ApplyTapePositions()
	{
		using TS = MCDSTapeState;
		const double alpha = pTapeState->Get(TS::ALPHA);
		// Move the ALPHA pointer within its central range, then scroll the scale beyond it.
		const double pointerAlpha = max(-4.0, min(28.0, alpha));
		const float scaleOffset = static_cast<float>((alpha - pointerAlpha) * 8.0 / 1719.0);
		if (anim_needle_alpha != (UINT)-1) STS()->SetAnimation(anim_needle_alpha, (pointerAlpha + 4.0) / 32.0);
		if (anim_needle_alt != (UINT)-1) STS()->SetAnimation(anim_needle_alt, pTapeState->Get(TS::ALT_ACCEL));

		if (!STS()->Get_vis() || !hF6_dev) return;
		// Apply the offset to the original UVs, never to the previous frame.
		auto updateTape = [&](DWORD group, const std::vector<NTVERTEX>& originalVtx, const std::vector<float>& originalTV, std::vector<WORD>& idx, DWORD nVtx, float dy)
		{
			if (originalVtx.empty()) return;
			std::vector<NTVERTEX> vtx = originalVtx;
			for (DWORD i = 0; i < nVtx; ++i) vtx[i].tv = originalTV[i] - dy;
			GROUPEDITSPEC ges = {};
			ges.flags = GRPEDIT_VTXTEX;
			ges.nVtx = nVtx;
			ges.Vtx = vtx.data();
			ges.vIdx = idx.data();
			oapiEditMeshGroup(hF6_dev, group, &ges);
		};

		// Group 79 stays fixed; only the lower or upper ALPHA tape moves.
		updateTape(80, alpha2Vtx, alpha2TV, alpha2Idx, alpha2Edit.nVtx, min(0.0f, scaleOffset));
		updateTape(88, alpha1Vtx, alpha1TV, alpha1Idx, alpha1Edit.nVtx, max(0.0f, scaleOffset));
		updateTape(76, accelVtx, accelTV, accelIdx, accelEdit.nVtx, static_cast<float>(pTapeState->Get(TS::ACCEL)));
		updateTape(77, mVtx, mTV, mIdx, mEdit.nVtx, static_cast<float>(pTapeState->Get(TS::MVEL)));
		updateTape(78, ktVtx, ktTV, ktIdx, ktEdit.nVtx, static_cast<float>(pTapeState->Get(TS::EAS)));
		updateTape(81, hdotVtx, hdotTV, hdotIdx, hdotEdit.nVtx, static_cast<float>(pTapeState->Get(TS::ALT_RATE)));
		updateTape(82, altVtx, altTV, altIdx, altEdit.nVtx, static_cast<float>(pTapeState->Get(TS::ALT)));
		updateTape(83, rdrVtx, rdrTV, rdrIdx, rdrEdit.nVtx, static_cast<float>(pTapeState->Get(TS::RDR_ALT)));
	}

	// Rebuild mesh references when the cockpit visual is created or recreated.
	void PanelF6::VisualCreated()
	{
		if (!bHasMEDS)
		{
			hF6_dev = STS()->GetDevMesh(STS()->Get_vis(), GetVCMeshIndex());
			ApplyHSIPositions();

			// Find the original tape mesh groups for UV updates and physical calibration.
			MESHGROUP* gAlpha1 = oapiMeshGroup(GetVCMeshHandle(), 88);
			MESHGROUP* gAlpha2 = oapiMeshGroup(GetVCMeshHandle(), 80);
			MESHGROUP* gAccel = oapiMeshGroup(GetVCMeshHandle(), 76);
			MESHGROUP* gM = oapiMeshGroup(GetVCMeshHandle(), 77);
			MESHGROUP* gKT = oapiMeshGroup(GetVCMeshHandle(), 78);
			MESHGROUP* gHdot = oapiMeshGroup(GetVCMeshHandle(), 81);
			MESHGROUP* gAlt = oapiMeshGroup(GetVCMeshHandle(), 82);
			MESHGROUP* gRdr = oapiMeshGroup(GetVCMeshHandle(), 83);

			if (!hF6_dev || !gAlpha1 || !gAlpha2 || !gAccel || !gM || !gKT || !gHdot || !gAlt) return;

			// Cache original vertices, texture coordinates and edit indices.
			auto initVTX = [](MESHGROUP* g, std::vector<NTVERTEX>& vtx, std::vector<float>& tv, std::vector<WORD>& idx, GROUPEDITSPEC& edit)
				{
					vtx.assign(g->Vtx, g->Vtx + g->nVtx);
					tv.resize(g->nVtx);
					idx.resize(g->nVtx);

					for (DWORD i = 0; i < g->nVtx; i++)
					{
						tv[i] = g->Vtx[i].tv;
						idx[i] = static_cast<WORD>(i);
					}

					edit.flags = GRPEDIT_VTXTEXV;
					edit.nVtx = g->nVtx;
					edit.Vtx = vtx.data();
					edit.vIdx = idx.data();
				};

			initVTX(gAlpha1, alpha1Vtx, alpha1TV, alpha1Idx, alpha1Edit);
			initVTX(gAlpha2, alpha2Vtx, alpha2TV, alpha2Idx, alpha2Edit);
			initVTX(gAccel, accelVtx, accelTV, accelIdx, accelEdit);
			initVTX(gM, mVtx, mTV, mIdx, mEdit);
			initVTX(gKT, ktVtx, ktTV, ktIdx, ktEdit);
			initVTX(gHdot, hdotVtx, hdotTV, hdotIdx, hdotEdit);
			initVTX(gAlt, altVtx, altTV, altIdx, altEdit);
			if (gRdr) initVTX(gRdr, rdrVtx, rdrTV, rdrIdx, rdrEdit);
			// Derive each tape's physical slew rate from its original mesh UVs.
			pTapeState->CalibrateTape(MCDSTapeState::ACCEL, gAccel);
			pTapeState->CalibrateTape(MCDSTapeState::MVEL, gM);
			pTapeState->CalibrateTape(MCDSTapeState::EAS, gKT);
			pTapeState->CalibrateTape(MCDSTapeState::ALT_RATE, gHdot);
			pTapeState->CalibrateTape(MCDSTapeState::ALT, gAlt);
			pTapeState->CalibrateTape(MCDSTapeState::RDR_ALT, gRdr);
			ApplyTapePositions();
		}
	}
}
