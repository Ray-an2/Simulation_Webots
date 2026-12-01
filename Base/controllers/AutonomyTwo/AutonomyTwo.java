
import java.util.ArrayList;
import java.util.List;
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

	// ===== Constantes de réglage (vitesses en % de la vitesse max, cf. move()) =====
	/** C0 : vitesse d'avance pendant l'exploration */
	private static final double EXPLORATION_SPEED = 50;
	/** C0 : écart maximal de vitesse entre les deux roues dû à la dérive (en %) */
	private static final double MAX_DRIFT = 10;
	/** C0 : variation maximale de la dérive à chaque pas (en %) */
	private static final double DRIFT_STEP = 1;
	/** C3 : seuil IR au-dessus duquel on considère qu'il y a un obstacle (repos ≈ 67) */
	private static final double IR_THRESHOLD = 100;
	/** C3 : vitesse de rotation sur place pendant l'évitement */
	private static final double ROTATION_SPEED = 30;
	/** C2 : vitesse de base quand la cible est à la limite de portée de la caméra */
	private static final double ATTRACTION_MAX_SPEED = 60;
	/** C2 : vitesse de base quand la cible est juste devant le robot */
	private static final double ATTRACTION_MIN_SPEED = 20;
	/** C2 : gain de rotation k (y est en mètres, |y| reste sous 0,25 m environ) */
	private static final double TURN_GAIN = 5;
	/** C5 : profondeur x (en mètres) sous laquelle la cible est considérée atteinte.
	 *  x est mesuré jusqu'au centre de la cible (cube de 10 cm), donc la face
	 *  avant de la cible est à environ x - 0,05 m de la caméra. */
	private static final double STOP_DISTANCE = 0.1;
	/** Portée de la reconnaissance de la caméra (maxRange du PROTO), en mètres */
	private static final double CAMERA_RANGE = 0.5;

	// ===== État interne (volontairement minimal : l'agent est réactif) =====
	private final Random random = new Random();
	/** C0 : dérive courante, positive = le robot tourne à gauche */
	private double drift = 0;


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
		while (step(timeStep) != -1) {
			// 1. Perception : on relit les capteurs à chaque pas, sans rien mémoriser
			double[] ps = readDistanceSensorValues();
			// null si la caméra ne reconnaît pas la cible à ce pas
			CameraRecognitionObject target = targetDetected(cameraDetection());

			// 2. Subsomption : les couches sont essayées de la plus prioritaire à la
			// moins prioritaire. Chaque méthode renvoie true si sa condition est vraie,
			// et dans ce cas c'est elle qui a commandé les moteurs pour ce pas.
			// Le || s'arrête au premier true : les couches du dessous ne sont pas
			// consultées, c'est exactement la suppression (S) du schéma.
			// Les couches C1 et C4 seront ajoutées ici à leur place.
			// C5 est au-dessus de C3 : en arrivant, les IR voient aussi la cible
			// et C3 ferait tourner le robot au lieu de l'arrêter.
			boolean handled = stopLayer(target)
					|| avoidanceLayer(ps)
					|| attractionLayer(target)
					|| explorationLayer();
		}
	}

	/**
	 * C5 Arrêt : active si la caméra voit la cible à moins de STOP_DISTANCE.
	 * Le robot s'arrête et allume ses LEDs pour signaler qu'il a atteint la cible.
	 * Pas de mémoire : une fois arrêté, la cible reste visible et proche, donc
	 * la condition reste vraie aux pas suivants et le robot ne repart pas.
	 * @param target la cible reconnue par la caméra, ou null
	 * @return true si la cible est atteinte (la couche a commandé les moteurs)
	 */
	private boolean stopLayer(CameraRecognitionObject target) {
		if (target == null || target.getPosition()[0] > STOP_DISTANCE) {
			return false;  // cible non vue ou encore loin : on laisse la main aux couches du dessous
		}

		move(0, 0);
		for (int i = 0; i < leds.length; i++) {
			setLED(i, true);
		}
		return true;
	}

	/**
	 * C3 Évitement : active si un capteur avant (ps0, ps1 à droite, ps6, ps7 à
	 * gauche) dépasse IR_THRESHOLD. Le robot tourne alors sur place, du côté
	 * opposé à l'obstacle, jusqu'à ce que l'avant soit dégagé.
	 * @param ps valeurs des 8 capteurs IR
	 * @return true si un obstacle est devant (la couche a commandé les moteurs)
	 */
	private boolean avoidanceLayer(double[] ps) {
		boolean obstacleAhead = ps[0] > IR_THRESHOLD || ps[1] > IR_THRESHOLD
				|| ps[6] > IR_THRESHOLD || ps[7] > IR_THRESHOLD;
		if (!obstacleAhead) {
			return false;  // rien devant : on laisse la main aux couches du dessous
		}

		// On compare l'intensité des deux côtés pour savoir où est l'obstacle
		double rightFront = ps[0] + ps[1];
		double leftFront = ps[6] + ps[7];
		if (rightFront > leftFront) {
			move(-ROTATION_SPEED, ROTATION_SPEED);   // obstacle à droite : rotation sur place vers la gauche
		} else {
			move(ROTATION_SPEED, -ROTATION_SPEED);   // obstacle à gauche : rotation sur place vers la droite
		}
		return true;
	}

	/**
	 * C2 Attraction : active si la caméra reconnaît la cible. Le robot avance
	 * en tournant vers elle, d'autant plus fort qu'elle est décalée sur le côté,
	 * et ralentit à mesure qu'il s'en approche.
	 * @param target la cible reconnue par la caméra, ou null
	 * @return true si la cible est vue (la couche a commandé les moteurs)
	 */
	private boolean attractionLayer(CameraRecognitionObject target) {
		if (target == null) {
			return false;  // cible non vue : on laisse la main aux couches du dessous
		}

		// Position de la cible dans le repère de la caméra :
		// x = profondeur (devant le robot), y = décalage latéral (> 0 à gauche)
		double[] position = target.getPosition();
		double x = position[0];
		double y = position[1];

		// V diminue avec x : rapide quand la cible est loin, lent quand elle est proche
		double depthRatio = Math.min(x / CAMERA_RANGE, 1);
		double speed = ATTRACTION_MIN_SPEED + (ATTRACTION_MAX_SPEED - ATTRACTION_MIN_SPEED) * depthRatio;

		// vG = V(1 - k.y), vD = V(1 + k.y) : cible à gauche (y > 0), la roue droite
		// va plus vite et le robot tourne à gauche
		double left = speed * (1 - TURN_GAIN * y);
		double right = speed * (1 + TURN_GAIN * y);
		move(clampSpeed(left), clampSpeed(right));
		return true;
	}

	/**
	 * Borne une vitesse à l'intervalle accepté par move()
	 * @param speed vitesse en %
	 * @return la vitesse ramenée dans [-100, 100]
	 */
	private double clampSpeed(double speed) {
		return Math.max(-100, Math.min(100, speed));
	}

	/**
	 * C0 Exploration : toujours active (couche la plus basse, elle commande
	 * quand aucune autre couche ne le fait). Le robot avance avec une légère
	 * dérive aléatoire pour ne pas repasser toujours par le même chemin.
	 * @return toujours true
	 */
	private boolean explorationLayer() {
		// Marche aléatoire : la dérive change un peu à chaque pas au lieu d'être
		// retirée au hasard à chaque fois, sinon le robot tremblerait sur place.
		drift += (random.nextDouble() * 2 - 1) * DRIFT_STEP;
		drift = Math.max(-MAX_DRIFT, Math.min(MAX_DRIFT, drift));

		// drift > 0 : la roue droite va plus vite, le robot tourne à gauche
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
