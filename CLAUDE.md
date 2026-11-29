# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project

University multi-agent systems project (Master Informatique, in French): design agents that drive e-puck robots in the **Webots** simulator (R2023a) to find and reach a target placed somewhere unknown in the environment. The project has 3 stages, one for each level of autonomy. Comments, commit messages and docs are in French.

**The user's assignment is the level-2 reactive agent** (`AutonomyTwo`, reactive variant): a single robot (`epuck0`) in the `obstacles_challenge*.wbt` worlds, with no odometry and no communication. It can only react to its IR sensors (obstacle avoidance) and its camera recognition (`targetDetected`) to find and reach the target.

The user's design is a **Brooks subsumption architecture**, not the teammate's state machine (`Machine à état Agent lv2.png`, which is also reactive but is not to be reused: originality is graded). See `Base/Diagramme/image/Schéma de Brooks Agent réactif lv2 .png`. Layers, highest priority first (an active layer replaces the output of all layers below it):
- C5 Arrêt (camera, target close): motors at 0, LEDs on.
- C4 Dégagement (front IR, robot stuck): back up, then rotate by a random angle.
- C3 Évitement (front IR ps0, ps1, ps6, ps7, obstacle ahead): rotate in place.
- C2 Attraction (camera, target seen): turn according to the target's lateral offset `y` from `CameraRecognitionObject.getPosition()`.
- C1 Suivi de mur (side IR ps2, ps5): keep a constant distance to the followed wall.
- C0 Exploration: move forward with a slight random drift.

The full design is in `Rapport-Liutwin.odt` (the user's own report, separate from the group report `Rapport-RP_RB_LP.odt`; read it by unzipping `content.xml`). Key points to respect when coding:
- One layer drives the motors per step (no summing of commands). Internal state is limited to a few variables: the followed side, a blocked-step counter and the current maneuver's timer. No map, no position history.
- C4 triggers after the front stays blocked for several steps, or on left/right oscillation. While it runs (fixed duration), lower layers are not consulted, and the followed side switches when it ends.
- C1 also switches the followed side after `T_SWITCH` seconds without seeing the target, so the robot can reach wall blocks that are not connected to the outer wall.
- C2: `vG = V·(1 − k·y)`, `vD = V·(1 + k·y)` (y > 0 means the target is on the left), and V decreases with the depth x. If the target is visible but the front is blocked, follow the wall on the target's side for a limited time (a reactive Bug algorithm) instead of oscillating between C2 and C3.
- C5 sits above C3 because the IR sensors also see the target when the robot arrives.
- Tunable constants: `SEUIL_IR`, `D_STOP`, `V`, `k`, `T_SWITCH`, tuned on the 4 `obstacles_challenge*` worlds.
- Camera recognition (`protos/E-puckCameraRecognition.proto`) has `maxRange 0.5`, so x ∈ [0, 0.5] and the target is only seen within 50 cm. `occlusion` is not set there, so the Webots default applies.

Top-level files: `README.md`, `PriseEnMain.txt` (notes from the getting-started exercise: motor speeds and sensor thresholds for the level-1 obstacle-avoidance state machine), the project brief `Projet Résolution de problèmes.pdf` and the report `Rapport-RP_RB_LP.odt`. `Base/` is the Webots project directory. All paths below are relative to it.

## Layout and how the pieces connect

- `worlds/*.wbt`: Webots worlds. Each robot node's `controller "<Name>"` field selects the folder under `controllers/<Name>/` that Webots runs.
  - `obstacles_challenge*.wbt` (level 2; w1–w3 are layout variants to test the agent on): one `DEF epuck0 E-puckCameraRecognition` robot running `AutonomyTwo`, plus a `DEF target Cible`.
  - `find_the_target.wbt` (level 3, not the user's assignment): a supervisor robot running `Supervisor` and a `DEF target CibleWithRange`. Robots are not set in the world file: the supervisor places up to `NB_EPUCK` (8) robots named `epuck0..7`, assigns them the `AutonomyThree` controller, places the target, pauses the simulation once every robot is within `RANGE_DETECTION` (0.25 m) of the target, and prints an efficiency score (initial distance to target / distance travelled).
- `protos/`: custom PROTOs. The camera's recognition step identifies objects by model name: the target has model `"cible"` and the robots `"e-puck"`. `targetDetected()` and `otherRobotsDetected()` rely on these strings.
- `controllers/AutonomyTwo/AutonomyTwo.java`, `controllers/AutonomyThree/AutonomyThree.java`: the controllers Webots actually runs (default package, compiled by Webots into `.class` files next to the source). They are templates with helper methods and an empty `while (step(timeStep) != -1)` loop in `run()`, where the agent behaviour goes. `AutonomyTwo.java` now holds the **reactive** template (copied from `twoReactive`); `AutonomyThree.java` still holds the *cognitive* template. The cognitive templates add odometry (`localise`/`getPosition`/`moveTowards`, inner `Odometry` class marked "Do NOT modify") and emitter/receiver messaging (`broadcastMessage`/`checkMailBox`). The reactive agent must not use those. The brief requires one reactive AND one cognitive agent, so level 3 is the cognitive one.
- `controllers/Supervisor/Supervisor.c`: C supervisor, built with the Webots `Makefile.include` (needs `WEBOTS_HOME`).
- `Java workspace/Controller/`: Eclipse project for editing with autocompletion (classpath `lib/Controller.jar`, JavaSE-12). Its `src/` has packaged copies: `twoReactive`/`threeReactive` (reactive templates: sensors, `move`, LEDs, camera detection only) and `twoCognitive`/`threeCognitive` (the same as the files in `controllers/` plus a `package` line). **Webots does not run these.** To run the level-2 reactive agent, its code (based on `src/twoReactive/AutonomyTwo.java`) has to end up in `controllers/AutonomyTwo/AutonomyTwo.java` with the `package` line removed.
- `Diagramme/`: state-machine diagrams for the agents (Excalidraw sources in `model/`, PNG exports in `image/`). The level-2 one is `Machine à état Agent lv2.png` (source `model/machine a etat lv2.excalidraw`); `machine_etat-eviter` is the obstacle-avoidance sub-machine.
- `Tutoriels/` and `plugins/`: stock Webots tutorial and e-puck plugin material, for reference only.

## Building and running

There is no test suite or linter. Open a world in Webots (`File > Open World`, or `webots Base/worlds/obstacles_challenge.wbt`). Webots compiles the Java controllers when the simulation starts or when you use its "Build" button in the text editor. To compile outside Webots, build against the Webots Java library, e.g.:

```
javac -cp "$WEBOTS_HOME/lib/controller/java/Controller.jar" Base/controllers/AutonomyTwo/AutonomyTwo.java
```

Supervisor: `make` in `Base/controllers/Supervisor/` (requires `WEBOTS_HOME`).

## Robot API notes

- Control time step: 64 ms in the Java controllers, 32 ms in the supervisor.
- IR sensors `ps0`–`ps7`: values range from about 67 (nothing nearby) to about 750 (contact). ps0/ps1 are front-right, ps6/ps7 front-left.
- `move()` takes percentages in [-100, 100], scaled to a max wheel velocity of 6.2.
- `targetDetected(cameraDetection())` returns the target's `CameraRecognitionObject` (or null); its `getPositionOnImage()` can be used to steer towards it.
