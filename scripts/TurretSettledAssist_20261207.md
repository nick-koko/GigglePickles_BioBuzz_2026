# TeleOp settled-error correction trial

User requested software correction based on logs34/35. Pickles2026Teleop now selects ENABLE_SETTLED_ERROR_ASSIST=true in TurretSubsystem2026. Previous ENABLE_NEGATIVE_ANGLE_ASSIST=false; newhelper suppressesoldhelper ifboth enabled. Zero,encoder ratios/signs,quadrature reference, servo mapping, KP.32, KI.15, integraltrust2deg andfallback8deg remain unchanged. Autonomous/bench/defaultcontroller callers do not opt in.

Newnonintegratinghelperuses cached quadratureerror q=target-measured andsignedanalog-minus-quadraturedisagreement d; analogerror a=q-d. Bothmustindicate samecorrectiondirection, finite andnonzero; disagreementmustbe<=3deg and<=existingfaultdisagreementlimit. Commonerror=sign(q)*min(abs(q),abs(a)). This3deglimit is specific tosmallnonintegratingassistance; itdoesnotwidenthe2deg integraltrustthreshold orrelaxfaulttimer. Thusbothreadingsstillmustsupport correctionwhenintegralblocked at2.02deg. Doesnotinventcalibrationtruthorchoose oneencoderasabsolute.

Requires calibratedtrackingfeedback, reachabletarget, freshdt<=.15sec, chassisoptinnearstationary<=1in/s/3deg/s, targetrate<=3deg/s,commandwithintarget.1deg,turretvelocity<=10deg/s. Stableeligibilityanderror mustpersist.10sec; helpergain.35 after.75degdeadband,cap1deg,slew2deg/s. Invalid/moving/conflictingobservationsclearhelp; noaccumulation. Contributionincludedinsideexistingtotaltrim8deg/travelclamps andintegralantiwindup. Corrects bothsigns atallangles; nostaticfieldtargetoffset. Dwellaffects onlyhelper, notfeedpermission. HeldRT, committedvolleybehavior, motion/aimstartgates, RPMhold andmaps unchanged.

Newbasic/detailCSV fields: turret_settled_assist_deg(requestedhelperbeforetotalclamp),turret_common_error_deg, turret_settled_assist_state. Existingtotalappliedtrim/limit fields identify actualoutputclamping. Telemetryshowshelper/state. CONFIGcaptures allsixsettings. Converterrecognizesstates as text.

Recorded-sampleaudit (desiredhelpifothereligibility/dwellmet; notcounterfactualphysicalreplay):

| Session/sequence | Quadratureerror | Analogerror | Desiredextra correction |
|---|---:|---:|---:|
|34/11| -4.64 | -2.62 | -0.65deg |
|34/13| -0.60 | +0.08 | 0;directionconflict |
|35/15| +2.78 | +2.41 | +0.58deg |
|35/16| -0.61 | -0.70 | 0;deadband |
|35/18| +3.25 | +1.88 | +0.40deg |
|35/19| +2.82 | +1.42 | +0.23deg |

Thisdoesnotprovephysicalaimimprovement;analogcalibration/commonreferenceerrorsremainpossible. NoglobalRPMorPIDincrease, noRPMpivotdistancechange andnointakechangesinthistrial.

Rollback: set ENABLE_SETTLED_ERROR_ASSIST=false inPanels. To restore previousnegative-onlytrial too, set ENABLE_NEGATIVE_ANGLE_ASSIST=true. Otherwise both helpersoff retains existingPI.

Validation: robotbuildpassed;3693turretcontrollerchecks(includingbothsigns,settling,2degintegralguard,encoderconflict,largedisagreement,limits,motion,disable,stalesample,Stopandclosedloopmockplant),178logging,201shotcontrol,114weightedmapimport,9convertercheckspass. Mockplant confirmsboundedsoftwarebehaviorandbiasreduction,notphysicalservoresponseorscoring.
