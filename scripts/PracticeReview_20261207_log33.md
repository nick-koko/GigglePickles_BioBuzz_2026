# Latest practice: RPM, turret angle, field halves

Session20261207_220535_647_Pickles2026Teleop_cf0d2ebd, sourceDownloads/shot_detail (33).csv,241.926seconds.18 starts/feeds/timer completions. Operator confirmed notes1-18 match IDs1-18, first7 lower field. Upper18 result4/4. Outcomes: lower23/26; upper32/34, with both upper misses at17. Long-looking paths can still score; note2 3/4 with two looking long is not necessarily inconsistent.

## Orientation trial

New turret_angle_assist_deg exists and is nonzero in190 captured rows. During feed it contributes only at5/9/15: mean requested trim approximately-.19/-.15/-.14deg, maximum magnitude.24/.21/.35deg, below1deg cap. Mean early(first350ms) signed target-minus-measured aim error at negativecontroller angles<-45 is-2.14deg(n3), versus-3.78deg(n6) previous32; center+-30 is-.37deg(n6). No exact before/after pose/startup match. Resolved startup center changed-3.221deg to-.293deg. Improvement is encouraging, but cannot attribute all to assist; operator independently reports angles now aiming consistently. No reason to increase P/assist/boost from this alone.

## RPM and side comparison

Lower1:(30.450,9.403),58.594 nominalgoal-distance,3125.5RPM target,2/4 with longballs; upper9:(37.346,137.617),58.206in,3125.5RPM,4/4. Lower7:57.286in/3094.9RPM,2/2 one lookedlong. Upper12:58.624in/3125.5RPM,2/2. Lower2:60.450in/3179RPM,3/4 two lookedlong. Lower3-6 all4/4, so a whole-lower-half RPM reduction is not justified.

The side effect is an operator-observed trajectory difference, not stronger motor overspeed below: average within-volley RPM SD lower81RPM/upper88RPM. First two lower volleys mean measured-minus-target are-27/-19RPM, not sustained above-target overspeed. Transient logged ranges about-211..+132 and-179..+78RPM; upstream/cache timing cannot establish exact launch speeds. Battery filtered~13.40V first lower shot versus12.64V upper9, so battery/time and orientation are confounds. Do not treat the side distinction as proven physical goal asymmetry or an angle-RPM calibration.

Recommended architecture: independent lower/upper distance-to-RPM calibration curves, initially cloned from existing base so enabling separation alone changes no request. Keep separate positionRPM corrections physical/unmirrored and shared validated feed settings; preserve singleballbonus and heldRPM. Ensure later lower-side edits do not affect upper curves, any thresholdbonus, overrides, or fixed autonomousRPM. Normal lower-side tuning should target57-61in rather than blanket allbottom. Candidate conservative trial -20 to-25RPM there requires explicit choice; no numerical lowerRPM change made in this review.

## Volley17 aim conflict

17 is(100.947,131.497),3179RPM,target(56.054,86),heading87.2deg,controller-41.0deg,1/3 withrightmiss; operator requests-2finalX.13 is(101.711,131.075),3179RPM,target(56.288,86),heading82.6deg,controller-37.0deg,2/2. Centers0.873inapart, early measured errors-2.74/-2.45deg. Assist iszero at bothangles bydesign. They are effectively the same tuning neighborhood; a broad-2X correction would affect successful13 too. Treat this as nearby conflicting outcomes, not evidence of orientation RPM compensation. No map edit made during this analysis; retain requested17 adjustment as pending scope decision.

## Approved follow-up

User confirms13 was also near missing and requests17 correction despite overlap. Applied -2finalfieldX centered at(100.94709261195867,131.49669737327756),3inradialfade, physicalupperfield only.17 finalX56.0540116->54.0540116;13 receives tapered-1.6754859X. FinalY/RPM remainunchanged. Diagram regenerated.27mapimport,175logging,7explorer checks passed.
