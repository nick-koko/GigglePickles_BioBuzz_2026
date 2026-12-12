# Localization merge/edit audit — December11

Scope: currentcheckout againstDecember9commit8dfeb84, December10fast-forward2023fc2, recentDec8merges andworkingtree edits. Read-onlyrobot audit; no robot source changed.

Findings:
- Constants.java identical to8dfeb84: Pinpoint offsets−2.75/−6.75in, encoder model4Bar, bothdirectionsFORWARD, samehardwaremapname/localizerbuilder. GlobalRobotData andbuild/dependencyfiles unchanged. No committedlocalizationchange today.
- December10pull2023fc2 changes sixfiles forpartnerautonomous/LED/docs/tests; no activeTeleOp/localization changes. Reflog shows reset-toHEAD20:57:12 andfast-forwardpull20:57:13. Reflog alone doesnot establish resetmode orwhichuncommittededits werediscarded. Currentaimprofile differences aredocumented separately; they do notwriteodometrypose.
- No unresolvedconflictmarkers inTeamCode Java; gitdiff--check clean.
- CompetitionTeleOp componentregistration unchanged: onePedroComponent, thenregisteredsubsystems, thenBulkReadComponent. No addedmanualfollower.update orduplicatecomponent.
- Standalone/defaultpose andautonomoushandoffselection/consumption unchanged. Poseapplied onceatPlay via setStartingPose; staticconfiguredpose onlyconvertsdegrees toradians once. Currentelapsedaim timer/offset modifies finalaimX andmetadata, notPose orPinpoint. GradualfeatureOFF.
- ExistingGP2Back callssetPose(8.5,57.15,0). Thispredatescurrentchanges. Recentmatch6/8/9 sampleshave noreset-coordinate hits; no evidence itcausedtheir endingerror. Thereisnodedicatedreset event, soinstrumentitlater fordefinitiveaudit.
- Turretreads sharedback_left encoder butcurrentcalibration/P/Iedits do notreset/reconfigurethatencoder. StandalonebenchresetPosAndIMU isbench-only, notregisteredwithcompetitionTeleOp. No newrequiredhardwareorlocalizationfallback introduced.
- Todaysturretdiagnostics/calibration/shotaim changes canchangeaim/physicaloutput, butthereis no directnewwriter toreportedrobotposition inthosechanges.

Conclusion: no identified merge/edit regression explaining a growing10–17in reportedpositionerror. This doesnotrule out apre-existingsoftware/SDK/runtime issue, unrecordedcontrollerconfiguration/hardwarechange, inaccuratephysicalendpointestimate ortrackingproblem. RawPinpoint stateversusPedro pose andexplicitresetlog arestillneeded beforeassigningrootcause.
