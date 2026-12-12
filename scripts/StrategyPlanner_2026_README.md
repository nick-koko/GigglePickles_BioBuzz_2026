# Pickles offline match planner

Open `strategy_planner_2026.html` in a desktop or mobile browser. In the portable ZIP, open `Pickles_Strategy_Planner_2026.html`. The file includes its field artwork, diagrams, styles and code: no server, installation, account or internet connection is needed.

## Use it with students and the alliance partner

1. Answer **Match**: alliance view, qualification/playoff, expected result, opponent style and expected defense.
2. Answer **Auton**: confirm the partner contribution and choose the recommended routine or an explicit override. The plan shows the current Driver Station routine name; it does not select or run the robot’s autonomous code.
3. Answer **TeleOp**: partner scoring style, burst speed, collection ownership and shooting pockets. Recommendations include horizontal split, vertical split, one scorer with zone defense, and productive occupation of a stationary opponent’s preferred spot.
4. Answer **Endgame**: expected/actual autonomous tips, parking call, each robot’s balls aboard, alliance commitments and notes. The playoff load rule is applied separately to each robot.
5. Review all three field tabs. **Our cell facing up** updates our active scoring face. Defense and spot-pressure plans also expose a separate **Opponent cell up** selector; the hives are independent. **Highlight** separates return-to-shot, shooting and exit routes.
6. Have both drive teams teach back the roles and check the four agreement boxes. Agree READY FOUR → SHOOTING → CLEAR, crossings, hive flips, and the park call.
7. **Download brief** produces a separate, self-contained HTML report with all three diagrams. Print it or save a PDF with your browser. **Save answers / Load plan** moves the editable questionnaire between devices.

**New match** clears the prior partner and strategy answers after confirmation, keeping our team name.

Answers are saved locally when the browser permits storage for local files. Browser/private-mode behavior varies; the app reports blocked storage and still supports manual exports. Local autosave is not a backup and is not shared between devices. Nothing is uploaded. No robot code, shot maps, or controller settings are changed.

## Strategy and field conventions

- Based on the team’s December 12, 2026 briefing and follow-up answers.
- Drivers’ wall is at the bottom. Rows 1–6 count away from the drivers; left/right are driver-relative. Blue view rotates the artwork 180 degrees. These are team diagram coordinates, not a new Pedro coordinate frame.
- A is our robot, P is partner. Solid arrows return toward shooting, dashed routes exit, dotted lines into the hive represent shots. Circles identify example groups or pockets; they are not measured robot footprints.
- Routes are schematic agreements, not programmed trajectories or proven shot locations. Check physical clearance and practice the shooting pockets. The under-hive option defaults off and requires explicit clearance confirmation.
- The solo strategy targets two tips with a 2.5-tip plan; partner-eight and partner-preload strategies target three completed alliance tips. AprilTag recovery is a team strategy, not a promise that every run completes two tips. The coach must confirm the actual Init mode and partner timing.
- Both fast shooters alternate volley starts. A slow partner still announces shots and watches for hive changes. Defense holds an approach zone instead of chasing. Spot pressure means continuing to score into our own hive while occupying their preferred shooting pocket.
- Opponent’s flower is the last collection option when useful field groups are gone. Under defense, prefer separated second/fourth-row launch pockets when practiced. Qualification endgame protects both parks. Team playoff rule: three or more balls favors the final scoring load, subject to finishing before the clock expires.
- The default 15-second park call is an editable planning buffer, not a measured robot deadline.

## Ranking points and rules

The planner uses standard-event BIOBUZZ TU13 thresholds: four and seven total-match tips; SWARM uses at least 16 combined LEAVE/PARK points. A win contributes three RP, a tie one. The team’s conservative parking checklist—both leave, one autonomous park, both TeleOp parks—plans 21 points. The planner shows conditional targets, never guaranteed RP. Premier/championship thresholds may differ; confirm the event’s published rules.

Defense diagrams do not authorize pinning, damage, entanglement or interference with the opponent hive. Consult the current manual and referee guidance. Rules checked against [FIRST’s BIOBUZZ manual](https://ftc-resources.firstinspires.org/ftc/game/manual), TU13, §§10.5 and G417/G419–G421, on December 12, 2026.

## Maintain or rebuild

Strategy behavior and wording: `scripts/strategy_planner_2026.js`. Layout: `scripts/templates/strategy_planner_2026.html`. Builder: `scripts/build_strategy_planner_2026.py`. The builder reads Driver Station names from the three current autonomous source annotations, without editing them.

```sh
python3 scripts/build_strategy_planner_2026.py --zip
python3 scripts/build_strategy_planner_2026.py --check
python3 -m unittest discover -s scripts/tests -p test_strategy_planner_2026.py -v
```

Field artwork is bundled from the pinned Pedro Visualizer asset in `scripts/assets/pedro-biobuzz`. Attribution, Apache license and NOTICE are embedded in the planner and exported briefs. The rules links are optional references; they are not needed to run the planner offline.
