
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.Paths;
import java.nio.file.StandardOpenOption;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Random;

import com.cyberbotics.webots.controller.Camera;
import com.cyberbotics.webots.controller.CameraRecognitionObject;
import com.cyberbotics.webots.controller.DistanceSensor;
import com.cyberbotics.webots.controller.LED;
import com.cyberbotics.webots.controller.Motor;
import com.cyberbotics.webots.controller.Robot;

public class AutonomyTwo extends Robot {
	private int timeStep;
	private DistanceSensor[] distanceSensor;
	private Motor leftMotor;
	private Motor rightMotor;
	private Camera camera;
	private LED[] leds;

	// Constantes (vitesses en % de la vitesse max)

	// C0 Exploration
	private static final double EXPLORATION_SPEED = 50;
	private static final double MAX_DRIFT = 3;    // 10 faisait tourner le robot en rond
	private static final double DRIFT_STEP = 0.3;

	// C3 Évitement
	private static final double IR_THRESHOLD = 100;   // repos ~67
	private static final double ROTATION_SPEED = 30;
	private static final double SIDE_MARGIN = 50;

	// C2 Attraction
	private static final double ATTRACTION_MAX_SPEED = 60;  // cible à 50 cm
	private static final double ATTRACTION_MIN_SPEED = 20;  // cible juste devant
	private static final double TURN_GAIN = 5;              // k
	private static final double CAMERA_RANGE = 0.5;         // maxRange du PROTO

	// C5 Arrêt : x est mesuré jusqu'au centre du cube (10 cm)
	private static final double STOP_DISTANCE = 0.1;

	// C1 Suivi de mur
	private static final double WALL_DETECTION_THRESHOLD = 80;
	private static final double WALL_SETPOINT = 150;
	private static final double WALL_SPEED = 40;
	private static final double WALL_GAIN = 0.1;
	private static final double MAX_WALL_CORRECTION = 30;
	private static final double DIAGONAL_WEIGHT = 3;   // la diagonale varie peu (67 -> 100)
	private static final double IR_REST_VALUE = 67;
	// T_SWITCH : un tour de l'arène prend déjà ~160 s à WALL_SPEED
	private static final double SIDE_SWITCH_TIME = 180;
	// contournement du bout d'un mur
	private static final double WRAP_INNER_SPEED = 15;
	private static final double WRAP_TIME = 6;          // un demi-tour prend ~5 s
	private static final double MIN_WRAP_TIME = 1;      // en dessous : simple perte du mur
	private static final int ISLAND_WRAP_COUNT = 3;

	// C4 Dégagement
	private static final double BLOCKED_TIME = 3;
	private static final double BACKUP_TIME = 0.5;
	private static final double BACKUP_SPEED = 40;
	private static final double ESCAPE_ROTATION_TIME = 1.5;
	// angle aléatoire : 20 % -> ~85°, 50 % -> ~210°
	private static final double ESCAPE_MIN_ROTATION_SPEED = 20;
	private static final double ESCAPE_MAX_ROTATION_SPEED = 50;

	// État interne
	private final Random random = new Random();
	private double drift = 0;                                // C0, > 0 = vers la gauche
	private boolean followRightWall = random.nextBoolean();  // C1 : mur à droite (ps2) ou à gauche (ps5)
	private int stepsWithoutTarget = 0;                      // C1 : minuteur T_SWITCH
	private int stepsSinceWall = Integer.MAX_VALUE;          // C1 : pas depuis la perte du mur
	private int wrapCount = 0;                               // C1 : contournements sans angle rentrant
	private int blockedCounter = 0;                          // C4 : +2 si bloqué, -1 sinon
	private int maneuverSteps = 0;                           // C4 : pas restants de la manœuvre
	private double escapeRotationSpeed = 0;                  // C4 : > 0 = vers la gauche

	// Mesures pour les tests (n'influencent pas le comportement)
	private static final double TIME_LIMIT = 600;
	private final int[] stepsPerLayer = new int[6];


	public AutonomyTwo() {
		timeStep = 64;  // set the control time step

		// Sensors initialization
		// IR distance sensors
		distanceSensor = new DistanceSensor[8];
		String[] sensorNames = {
				"ps0", "ps1", "ps2", "ps3",
				"ps4", "ps5", "ps6", "ps7"
		};

		for (int i = 0; i < 8; i++) {
			distanceSensor[i] = this.getDistanceSensor(sensorNames[i]);
			distanceSensor[i].enable(timeStep);
		}

		// Camera
		camera=this.getCamera("camera");
		camera.enable(timeStep);
		camera.recognitionEnable(timeStep);

		// Actuators initialization
		// Motors
		leftMotor = this.getMotor("left wheel motor");
		rightMotor = this.getMotor("right wheel motor");
		leftMotor.setPosition(Double.POSITIVE_INFINITY);
		rightMotor.setPosition(Double.POSITIVE_INFINITY);
		leftMotor.setVelocity(0.0);
		rightMotor.setVelocity(0.0);

		// LEDS
		leds = new LED[10];
		String[] ledsNames = {
				"led0", "led1", "led2", "led3",
				"led4", "led5", "led6", "led7",
				"led8", "led9"
		};
		for (int i = 0; i < 10; i++) {
			leds[i] = this.getLED(ledsNames[i]);
		}
	}



	/**
	 * The main method of the robot behaviour
	 */
	public void run() {

		// main control loop: perform simulation steps of timeStep milliseconds
		// and leave the loop when the simulation is over
		int debugStep = 0;
		while (step(timeStep) != -1) {
			double[] ps = readDistanceSensorValues();
			CameraRecognitionObject target = targetDetected(cameraDetection());

			// mis à jour à chaque pas, quelle que soit la couche active
			updateFollowedSide(target);

			// Subsomption : la première couche active commande les moteurs
			int activeLayer;
			if (stopLayer(target)) {
				activeLayer = 5;
			} else if (escapeLayer(ps)) {
				activeLayer = 4;
			} else if (avoidanceLayer(ps)) {
				activeLayer = 3;
			} else if (attractionLayer(target)) {
				activeLayer = 2;
			} else if (wallFollowingLayer(ps)) {
				activeLayer = 1;
			} else {
				explorationLayer();
				activeLayer = 0;
			}

			stepsPerLayer[activeLayer]++;
			if (activeLayer == 5 || getTime() >= TIME_LIMIT) {
				move(0, 0);
				saveResult(activeLayer == 5);
				// les commandes ne partent qu'au step() suivant : on continue à
				// faire des pas sinon le robot ne s'arrête pas
				while (step(timeStep) != -1) {
				}
				break;
			}

			// DEBUG
			if (debugStep++ % 4 == 0) {
				System.out.printf("mur=%s contour=%s ilot=%d bloc=%d/%d manoeuvre=%d | avant ps7=%.0f ps0=%.0f | diag ps6=%.0f ps1=%.0f | cotes ps5=%.0f ps2=%.0f%n",
						followRightWall ? "D" : "G",
						stepsSinceWall < secondsToSteps(WRAP_TIME) ? String.valueOf(stepsSinceWall) : "-",
						wrapCount,
						blockedCounter, 2 * secondsToSteps(BLOCKED_TIME), maneuverSteps,
						ps[7], ps[0], ps[6], ps[1], ps[5], ps[2]);
			}
		}
	}

	/**
	 * C5 Arrêt : cible vue à moins de STOP_DISTANCE -> arrêt et LEDs allumées.
	 */
	private boolean stopLayer(CameraRecognitionObject target) {
		if (target == null || target.getPosition()[0] > STOP_DISTANCE) {
			return false;
		}

		move(0, 0);
		for (int i = 0; i < leds.length; i++) {
			setLED(i, true);
		}
		return true;
	}

	/**
	 * C4 Dégagement : quand le robot est coincé, recule puis tourne d'un angle aléatoire, et change de côté suivi à la fin.
	 * Le compteur à fuite détecte à la fois un blocage continu et une oscillation (bloqué plus d'un pas sur trois).
	 */
	private boolean escapeLayer(double[] ps) {
		if (maneuverSteps == 0) {
			if (isFrontBlocked(ps)) {
				blockedCounter += 2;
			} else {
				blockedCounter = Math.max(0, blockedCounter - 1);
			}
			if (blockedCounter < 2 * secondsToSteps(BLOCKED_TIME)) {
				return false;
			}

			// début de la manœuvre, le sens est tiré une seule fois
			blockedCounter = 0;
			maneuverSteps = secondsToSteps(BACKUP_TIME) + secondsToSteps(ESCAPE_ROTATION_TIME);
			double speed = ESCAPE_MIN_ROTATION_SPEED
					+ random.nextDouble() * (ESCAPE_MAX_ROTATION_SPEED - ESCAPE_MIN_ROTATION_SPEED);
			escapeRotationSpeed = random.nextBoolean() ? speed : -speed;
		}

		if (maneuverSteps > secondsToSteps(ESCAPE_ROTATION_TIME)) {
			move(-BACKUP_SPEED, -BACKUP_SPEED);
		} else {
			move(-escapeRotationSpeed, escapeRotationSpeed);
		}
		maneuverSteps--;
		if (maneuverSteps == 0) {
			switchFollowedSide();
		}
		return true;
	}

	private boolean isFrontBlocked(double[] ps) {
		return ps[0] > IR_THRESHOLD || ps[1] > IR_THRESHOLD
				|| ps[6] > IR_THRESHOLD || ps[7] > IR_THRESHOLD;
	}

	private int secondsToSteps(double seconds) {
		return (int) Math.round(seconds * 1000 / timeStep);
	}

	/**
	 * C3 Évitement : obstacle devant -> rotation sur place jusqu'à ce que l'avant soit libre.
	 */
	private boolean avoidanceLayer(double[] ps) {
		if (!isFrontBlocked(ps)) {
			return false;
		}

		double rightFront = ps[0] + ps[1];
		double leftFront = ps[6] + ps[7];
		boolean rightBlocked = ps[0] > IR_THRESHOLD || ps[1] > IR_THRESHOLD;
		boolean leftBlocked = ps[6] > IR_THRESHOLD || ps[7] > IR_THRESHOLD;
		double followedSideValue = followRightWall ? ps[2] : ps[5];
		boolean turnLeft;
		if (followedSideValue > WALL_DETECTION_THRESHOLD) {
			// angle rentrant : on tourne à l'opposé du mur suivi
			turnLeft = followRightWall;
			wrapCount = 0;  // le mur est relié à un autre, ce n'est pas un îlot
		} else if (rightBlocked != leftBlocked) {
			turnLeft = rightBlocked;
		} else if (rightFront - leftFront > SIDE_MARGIN) {
			turnLeft = true;
		} else if (leftFront - rightFront > SIDE_MARGIN) {
			turnLeft = false;
		} else {
			// obstacle en face : le côté suivi départage
			turnLeft = followRightWall;
		}

		if (turnLeft) {
			move(-ROTATION_SPEED, ROTATION_SPEED);
		} else {
			move(ROTATION_SPEED, -ROTATION_SPEED);
		}
		return true;
	}

	/**
	 * C2 Attraction : cible vue -> on avance vers elle en ralentissant à l'approche.
	 */
	private boolean attractionLayer(CameraRecognitionObject target) {
		if (target == null) {
			return false;
		}

		// x : profondeur, y : décalage latéral (> 0 à gauche)
		double[] position = target.getPosition();
		double x = position[0];
		double y = position[1];

		double depthRatio = Math.min(x / CAMERA_RANGE, 1);
		double speed = ATTRACTION_MIN_SPEED + (ATTRACTION_MAX_SPEED - ATTRACTION_MIN_SPEED) * depthRatio;

		// vG = V(1 - k.y), vD = V(1 + k.y)
		double left = speed * (1 - TURN_GAIN * y);
		double right = speed * (1 + TURN_GAIN * y);
		move(clampSpeed(left), clampSpeed(right));
		return true;
	}

	/**
	 * C1 Suivi de mur : régulateur proportionnel sur le capteur latéral du côté suivi (ps2 ou ps5), plus la diagonale pour corriger l'angle.
	 * Quand le mur disparaît, on contourne son extrémité. Après ISLAND_WRAP_COUNT contournements sans angle rentrant,
	 * on considère qu'on tourne autour d'un îlot et on change de côté.
	 */
	private boolean wallFollowingLayer(double[] ps) {
		double sideValue = followRightWall ? ps[2] : ps[5];
		double diagonalValue = followRightWall ? ps[1] : ps[6];
		if (sideValue < WALL_DETECTION_THRESHOLD) {
			if (stepsSinceWall >= secondsToSteps(WRAP_TIME)) {
				return false;  // pas de mur récent : terrain dégagé
			}
			// contournement du bout du mur
			stepsSinceWall++;
			if (followRightWall) {
				move(WALL_SPEED, WRAP_INNER_SPEED);
			} else {
				move(WRAP_INNER_SPEED, WALL_SPEED);
			}
			return true;
		}
		if (stepsSinceWall >= secondsToSteps(MIN_WRAP_TIME)
				&& stepsSinceWall < secondsToSteps(WRAP_TIME)) {
			wrapCount++;
			if (wrapCount >= ISLAND_WRAP_COUNT) {
				wrapCount = 0;
				switchFollowedSide();
				return false;
			}
		}
		stepsSinceWall = 0;

		// error > 0 : trop près du mur ou orienté vers lui
		double error = (sideValue - WALL_SETPOINT)
				+ DIAGONAL_WEIGHT * (diagonalValue - IR_REST_VALUE);
		double correction = Math.max(-MAX_WALL_CORRECTION,
				Math.min(MAX_WALL_CORRECTION, WALL_GAIN * error));

		if (followRightWall) {
			move(WALL_SPEED - correction, WALL_SPEED + correction);
		} else {
			move(WALL_SPEED + correction, WALL_SPEED - correction);
		}
		return true;
	}

	// T_SWITCH : change de côté suivi après SIDE_SWITCH_TIME s sans voir la cible
	private void updateFollowedSide(CameraRecognitionObject target) {
		if (target != null) {
			stepsWithoutTarget = 0;
			return;
		}
		stepsWithoutTarget++;
		if (stepsWithoutTarget * timeStep >= SIDE_SWITCH_TIME * 1000) {
			switchFollowedSide();
			stepsWithoutTarget = 0;
		}
	}

	private void switchFollowedSide() {
		followRightWall = !followRightWall;
		stepsSinceWall = secondsToSteps(WRAP_TIME);  // annule le contournement en cours
	}

	/**
	 * Ajoute une ligne pour l'essai dans resultats/resultats.csv
	 * (format français pour Excel / LibreOffice).
	 */
	private void saveResult(boolean success) {
		int totalSteps = 0;
		for (int steps : stepsPerLayer) {
			totalSteps += steps;
		}
		String world = Paths.get(getWorldPath()).getFileName().toString().replace(".wbt", "");

		StringBuilder line = new StringBuilder();
		line.append(world);
		line.append(';').append(success ? 1 : 0);
		line.append(';').append(String.format(Locale.FRANCE, "%.2f", getTime()));
		for (int layer = 0; layer < stepsPerLayer.length; layer++) {
			line.append(';').append(String.format(Locale.FRANCE, "%.1f", 100.0 * stepsPerLayer[layer] / totalSteps));
		}

		Path file = Paths.get(getProjectPath(), "resultats", "resultats.csv");
		try {
			Files.createDirectories(file.getParent());
			if (!Files.exists(file)) {
				Files.write(file, List.of("monde;reussite;temps_s;C0_%;C1_%;C2_%;C3_%;C4_%;C5_%"));
			}
			Files.write(file, List.of(line.toString()), StandardOpenOption.APPEND);
			System.out.println("RESULTAT : " + line);
		} catch (IOException e) {
			System.err.println("Impossible d'écrire " + file + " : " + e.getMessage());
		}
	}

	private double clampSpeed(double speed) {
		return Math.max(-100, Math.min(100, speed));
	}

	/**
	 * C0 Exploration : avance avec une légère dérive aléatoire.
	 */
	private boolean explorationLayer() {
		drift += (random.nextDouble() * 2 - 1) * DRIFT_STEP;
		drift = Math.max(-MAX_DRIFT, Math.min(MAX_DRIFT, drift));

		move(EXPLORATION_SPEED - drift / 2, EXPLORATION_SPEED + drift / 2);
		return true;
	}

	/**
	 * 
	 * @return a double array with values for each IR sensor 
	 * Each value is between approx. [67 ; 750 (very close - contact)]
	 * (see https://cyberbotics.com/doc/guide/epuck)
	 */
	protected double[] readDistanceSensorValues() {
		// read sensors outputs
		double[] psValues = {0, 0, 0, 0, 0, 0, 0, 0};
		for (int i = 0; i < 8 ; i++)
			psValues[i] = distanceSensor[i].getValue();

		return psValues;
	}

	/**
	 *  Set powers to left and right motors
	 * @param left : a value between [-100;100]%
	 * @param right : a value between [-100;100]%
	 */
	protected void move(double left, double right) {
		double max=6.2;
		getMotor("left wheel motor").setVelocity(left * max / 100);
		getMotor("right wheel motor").setVelocity(right * max / 100);
	}
	
	/**
	 * Switch on / off a LED according to its num ([0;9])
	 * @param num
	 * @param on : true if the LED is to be switched on, 
	 * or false if the LED is to be switched off
	 */
	protected void setLED(int num, boolean on) {
		if(num < 10) {
			leds[num].set(on ? 1 : 0);
		}
	}

	/**
	 * 
	 * @return an empty list if nothing is detected by the camera, 
	 * a list of CameraRecognitionObject otherwise (see https://cyberbotics.com/doc/reference/camera#camera-recognition-object)
	 */
	protected List<CameraRecognitionObject> cameraDetection() {
		ArrayList<CameraRecognitionObject> detected=new ArrayList<>();
		int nb=camera.getRecognitionNumberOfObjects();
		if(nb >0) {
			CameraRecognitionObject[] objects=camera.getRecognitionObjects();
			for(int i=0;i<objects.length;i++) {
				detected.add(objects[i]);
			}
		}
		return detected;
	}

	/**
	 * Look in a List of camera detected objects if the target is one of them 
	 * @param detected: a List of camera detected objects
	 * @return the target (a specific CameraRecognitionObject) or null
	 */
	protected CameraRecognitionObject targetDetected(List<CameraRecognitionObject> detected) {
		for(CameraRecognitionObject ob:detected) {
			if(ob.getModel().compareTo("cible") == 0)
				return ob;
		}
		return null;		
	}

	/**
	 * Look in a List of camera detected objects if other robots are recognized 
	 * @param detected: a List of camera detected objects
	 * @return a List of CameraRecognitionObject representing the other robots
	 */
	protected List<CameraRecognitionObject> otherRobotsDetected(List<CameraRecognitionObject> detected) {
		ArrayList<CameraRecognitionObject> robots=new ArrayList<>();
		for(CameraRecognitionObject ob:detected) {
			if(ob.getModel().compareTo("e-puck") == 0)
				robots.add(ob);
		}
		return robots;		
	}
	

	public static void main(String[] args) {
		AutonomyTwo controller = new AutonomyTwo();
		controller.run();
	}
	
}
