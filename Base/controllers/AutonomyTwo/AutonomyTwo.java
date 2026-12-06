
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

	// ===== Constantes de réglage (vitesses en % de la vitesse max, cf. move()) =====
	/** C0 : vitesse d'avance pendant l'exploration */
	private static final double EXPLORATION_SPEED = 50;
	/** C0 : écart maximal de vitesse entre les deux roues dû à la dérive (en %).
	 *  3 % à 50 % de vitesse donne un cercle d'environ 85 cm de rayon : la
	 *  trajectoire reste presque droite (avec 10 %, le rayon tombait à 26 cm et
	 *  le robot faisait demi-tour en une dizaine de secondes). */
	private static final double MAX_DRIFT = 3;
	/** C0 : variation maximale de la dérive à chaque pas (en %) */
	private static final double DRIFT_STEP = 0.3;
	/** C3 : seuil IR au-dessus duquel on considère qu'il y a un obstacle (repos ≈ 67) */
	private static final double IR_THRESHOLD = 100;
	/** C3 : vitesse de rotation sur place pendant l'évitement */
	private static final double ROTATION_SPEED = 30;
	/** C3 : écart minimal entre les capteurs avant droits (ps0 + ps1) et gauches
	 *  (ps6 + ps7) pour considérer que l'obstacle est nettement d'un côté */
	private static final double SIDE_MARGIN = 50;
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
	/** C1 : valeur du capteur latéral au-dessus de laquelle un mur est détecté sur le côté */
	private static final double WALL_DETECTION_THRESHOLD = 80;
	/** C1 : consigne, valeur que l'on veut lire sur le capteur latéral (distance à garder) */
	private static final double WALL_SETPOINT = 150;
	/** C1 : vitesse d'avance le long du mur */
	private static final double WALL_SPEED = 40;
	/** C1 : gain proportionnel (écart IR -> écart de vitesse entre les roues) */
	private static final double WALL_GAIN = 0.1;
	/** C1 : correction maximale appliquée à chaque roue (en %) */
	private static final double MAX_WALL_CORRECTION = 30;
	/** C1 : poids du capteur diagonal dans l'écart. La diagonale ne varie que de
	 *  67 (repos) à 100 (seuil de C3) : il faut l'amplifier pour qu'elle compte. */
	private static final double DIAGONAL_WEIGHT = 3;
	/** Valeur d'un capteur IR qui ne voit rien (mesurée entre 65 et 70) */
	private static final double IR_REST_VALUE = 67;
	/** C1 : T_SWITCH, durée (en secondes) sans voir la cible avant de changer de côté suivi.
	 *  Elle doit laisser à la règle de la main droite (ou gauche) le temps de faire
	 *  son travail : à WALL_SPEED (40 %, environ 5 cm/s), le seul tour de l'arène
	 *  (2 m x 2 m, 8 m de mur) prend déjà environ 160 s. Avec 30 s, le robot ne
	 *  longeait qu'1,5 m de mur avant de lâcher prise, et ne finissait jamais un tour. */
	private static final double SIDE_SWITCH_TIME = 180;
	/** C1 : vitesse de la roue côté mur pendant le contournement du bout d'un mur
	 *  (l'autre roue est à WALL_SPEED). 15 / 40 donne un arc d'environ 6 cm de
	 *  rayon : assez serré pour revenir le long de l'autre face d'un mur de 1 cm,
	 *  assez large pour que le robot ne touche pas l'extrémité du mur. */
	private static final double WRAP_INNER_SPEED = 15;
	/** C1 : durée maximale (en secondes) du contournement. Avec cet arc, un
	 *  demi-tour prend environ 5 s ; au-delà, il n'y a pas de mur à contourner
	 *  (le robot était dans un espace ouvert) et C0 reprend la main. */
	private static final double WRAP_TIME = 6;
	/** C1 : durée minimale (en secondes) d'un contournement pour qu'il compte dans
	 *  la détection d'îlot. Un vrai contournement dure 2,5 s (90°) à 5 s (180°) ;
	 *  en dessous d'1 s, c'est le capteur latéral qui a perdu le mur un instant. */
	private static final double MIN_WRAP_TIME = 1;
	/** C1 : nombre de contournements successifs, sans angle rentrant entre eux, au
	 *  bout duquel on considère que le robot tourne autour d'un îlot (mur qui ne
	 *  touche aucun autre mur). Un mur fin se contourne en 2 virages de 180° par
	 *  tour : 3 correspondent à un tour et demi. Le long d'un mur relié au reste,
	 *  les contournements alternent avec des angles rentrants et le compteur
	 *  dépasse rarement 2. */
	private static final int ISLAND_WRAP_COUNT = 3;
	/** C4 : durée (en secondes) pendant laquelle l'avant doit rester bloqué sans
	 *  interruption pour déclencher le dégagement. Une rotation de C3 à 30 % fait
	 *  environ 85° par seconde : 3 s correspondent à plus de 180°, ce qu'un angle
	 *  ou un cul-de-sac normal ne demande jamais. */
	private static final double BLOCKED_TIME = 3;
	/** C4 : durée du recul (en secondes) */
	private static final double BACKUP_TIME = 0.5;
	/** C4 : vitesse du recul */
	private static final double BACKUP_SPEED = 40;
	/** C4 : durée de la rotation (en secondes). Elle est fixe : c'est la vitesse
	 *  de rotation, tirée au hasard, qui rend l'angle aléatoire (angle = vitesse x durée). */
	private static final double ESCAPE_ROTATION_TIME = 1.5;
	/** C4 : bornes de la vitesse de rotation tirée au hasard. En 1,5 s, 20 % donne
	 *  environ 85° et 50 % environ 210°. */
	private static final double ESCAPE_MIN_ROTATION_SPEED = 20;
	private static final double ESCAPE_MAX_ROTATION_SPEED = 50;

	// ===== État interne (volontairement minimal : l'agent est réactif) =====
	private final Random random = new Random();
	/** C0 : dérive courante, positive = le robot tourne à gauche */
	private double drift = 0;
	/** C1 : côté du mur suivi (true = mur à droite, capteur ps2 ; false = à gauche, ps5).
	 *  Tiré au hasard au départ pour que deux essais ne suivent pas forcément le même chemin. */
	private boolean followRightWall = random.nextBoolean();
	/** C1 : nombre de pas écoulés depuis la dernière fois que la cible a été vue */
	private int stepsWithoutTarget = 0;
	/** C1 : nombre de pas depuis que le mur suivi n'est plus vu. Au départ, on
	 *  ne suit aucun mur : la valeur est déjà au maximum, pas de contournement. */
	private int stepsSinceWall = Integer.MAX_VALUE;
	/** C1 : nombre de contournements depuis le dernier angle rentrant (détection
	 *  d'îlot, sur le principe de l'algorithme de Pledge : on compte les virages,
	 *  pas les positions). Remis à 0 par C3 à chaque angle rentrant. */
	private int wrapCount = 0;
	/** C4 : compteur de blocage « à fuite » : +2 à chaque pas où l'avant est
	 *  bloqué, -1 à chaque pas où il est libre (sans descendre sous 0). */
	private int blockedCounter = 0;
	/** C4 : nombre de pas restants dans la manœuvre de dégagement (0 = pas de manœuvre) */
	private int maneuverSteps = 0;
	/** C4 : vitesse de rotation tirée au début de la manœuvre (> 0 = vers la gauche) */
	private double escapeRotationSpeed = 0;

	// ===== Mesures pour les tests =====
	// Le compteur ci-dessous est seulement écrit, jamais lu par les couches : il ne
	// change rien au comportement de l'agent (qui reste réactif), il sert
	// uniquement à remplir le fichier de résultats en fin d'essai.
	/** Durée maximale d'un essai (en secondes de temps simulé) : au-delà, l'essai
	 *  est compté comme un échec. 600 s laissent le temps à T_SWITCH (180 s) de
	 *  faire changer le côté suivi plusieurs fois. */
	private static final double TIME_LIMIT = 600;
	/** Nombre de pas passés dans chaque couche (indice = numéro de la couche, C0 à C5) */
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
		int debugStep = 0;  // DEBUG : compteur de pas pour l'affichage, à retirer
		while (step(timeStep) != -1) {
			// 1. Perception : on relit les capteurs à chaque pas, sans rien mémoriser
			double[] ps = readDistanceSensorValues();
			// null si la caméra ne reconnaît pas la cible à ce pas
			CameraRecognitionObject target = targetDetected(cameraDetection());

			// Minuteur T_SWITCH de C1, mis à jour à chaque pas quelle que soit la couche
			// active (sinon il ne compterait pas pendant l'évitement, par exemple)
			updateFollowedSide(target);

			// 2. Subsomption : les couches sont essayées de la plus prioritaire à la
			// moins prioritaire. Chaque méthode renvoie true si sa condition est vraie,
			// et dans ce cas c'est elle qui a commandé les moteurs pour ce pas.
			// Le else if s'arrête au premier true : les couches du dessous ne sont pas
			// consultées, c'est exactement la suppression (S) du schéma.
			// On retient le numéro de la couche qui a gagné, pour les mesures.
			// C5 est au-dessus de C3 : en arrivant, les IR voient aussi la cible
			// et C3 ferait tourner le robot au lieu de l'arrêter.
			// C4 est au-dessus de C3 : c'est justement quand C3 n'arrive pas à
			// dégager l'avant que C4 doit lui retirer la main.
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
				explorationLayer();  // C0 est toujours active
				activeLayer = 0;
			}

			// 3. Mesures (sans effet sur le comportement), puis fin de l'essai si la
			// cible est atteinte (C5 active) ou si le temps maximal est écoulé
			stepsPerLayer[activeLayer]++;
			if (activeLayer == 5 || getTime() >= TIME_LIMIT) {
				move(0, 0);  // en cas d'échec, le robot roulait encore
				saveResult(activeLayer == 5);
				// Les commandes (moteurs, LEDs) ne sont envoyées au simulateur qu'au
				// step() suivant : en sortant tout de suite de la boucle, l'arrêt
				// n'était jamais transmis et le robot gardait la vitesse de C2. On
				// continue donc à faire des pas, sans rien commander, jusqu'au Reset.
				while (step(timeStep) != -1) {
				}
				break;
			}

			// DEBUG : affichage temporaire pour régler les seuils (tous les 4 pas, soit
			// environ 4 lignes par seconde). Avant : ps0, ps7 ; diagonales : ps1, ps6 ;
			// côtés : ps2 (droite), ps5 (gauche). À retirer une fois les seuils réglés.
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
	 * C4 Dégagement : active quand le robot est coincé, c'est-à-dire quand le
	 * compteur de blocage atteint son seuil, puis pendant toute la manœuvre
	 * (durée fixe) : recul, puis rotation d'un angle aléatoire. Pendant ce temps
	 * les couches du dessous ne sont pas consultées. À la fin, le côté suivi change.
	 *
	 * Le compteur est « à fuite » (+2 quand l'avant est bloqué, -1 quand il est
	 * libre) pour détecter les deux cas du schéma sans mémoriser d'historique :
	 * - avant bloqué en continu : le compteur monte de 2 par pas et atteint le
	 *   seuil au bout de BLOCKED_TIME secondes ;
	 * - oscillation (bloqué, libre, bloqué...) : avec un simple compteur remis à 0
	 *   dès que l'avant se libère, elle ne serait jamais détectée. Ici, si le robot
	 *   est bloqué plus d'un pas sur trois, le compteur monte quand même, plus
	 *   lentement, et finit par déclencher le dégagement. Un angle normal (une
	 *   rotation puis un long passage libre) le laisse redescendre à 0.
	 * @param ps valeurs des 8 capteurs IR
	 * @return true si une manœuvre est en cours (la couche a commandé les moteurs)
	 */
	private boolean escapeLayer(double[] ps) {
		if (maneuverSteps == 0) {
			// Pas de manœuvre en cours : on met à jour le compteur de blocage
			if (isFrontBlocked(ps)) {
				blockedCounter += 2;
			} else {
				blockedCounter = Math.max(0, blockedCounter - 1);
			}
			if (blockedCounter < 2 * secondsToSteps(BLOCKED_TIME)) {
				return false;  // pas coincé : on laisse la main aux couches du dessous
			}

			// Coincé : on lance la manœuvre. L'angle aléatoire est tiré une seule
			// fois ici, sinon le robot changerait de sens à chaque pas.
			blockedCounter = 0;
			maneuverSteps = secondsToSteps(BACKUP_TIME) + secondsToSteps(ESCAPE_ROTATION_TIME);
			double speed = ESCAPE_MIN_ROTATION_SPEED
					+ random.nextDouble() * (ESCAPE_MAX_ROTATION_SPEED - ESCAPE_MIN_ROTATION_SPEED);
			escapeRotationSpeed = random.nextBoolean() ? speed : -speed;
		}

		// Manœuvre en cours : d'abord le recul, puis la rotation
		if (maneuverSteps > secondsToSteps(ESCAPE_ROTATION_TIME)) {
			move(-BACKUP_SPEED, -BACKUP_SPEED);
		} else {
			// escapeRotationSpeed > 0 : roue droite en avant, rotation vers la gauche
			move(-escapeRotationSpeed, escapeRotationSpeed);
		}
		maneuverSteps--;
		if (maneuverSteps == 0) {
			// Fin du dégagement : on change de côté suivi pour ne pas revenir
			// se coincer au même endroit en suivant le même mur
			switchFollowedSide();
		}
		return true;
	}

	/**
	 * Avant bloqué : un des capteurs avant (ps0, ps1, ps6, ps7) dépasse IR_THRESHOLD.
	 * C'est la condition de C3, partagée avec le compteur de blocage de C4.
	 * @param ps valeurs des 8 capteurs IR
	 * @return true si un obstacle est devant
	 */
	private boolean isFrontBlocked(double[] ps) {
		return ps[0] > IR_THRESHOLD || ps[1] > IR_THRESHOLD
				|| ps[6] > IR_THRESHOLD || ps[7] > IR_THRESHOLD;
	}

	/**
	 * Convertit une durée en nombre de pas de simulation (un pas dure timeStep ms)
	 * @param seconds durée en secondes
	 * @return le nombre de pas correspondant
	 */
	private int secondsToSteps(double seconds) {
		return (int) Math.round(seconds * 1000 / timeStep);
	}

	/**
	 * C3 Évitement : active si un capteur avant (ps0, ps1 à droite, ps6, ps7 à
	 * gauche) dépasse IR_THRESHOLD. Le robot tourne alors sur place jusqu'à ce que
	 * l'avant soit dégagé :
	 * - s'il longe le mur suivi (angle rentrant), il tourne à l'opposé de ce mur ;
	 * - sinon, si l'obstacle est nettement d'un côté, il tourne à l'opposé ;
	 * - si l'obstacle est en face (les deux côtés mesurent à peu près la même
	 *   chose), le côté suivi départage : mur suivi à droite -> on tourne à gauche,
	 *   pour que le mur finisse du côté suivi et que C1 prenne le relais.
	 * @param ps valeurs des 8 capteurs IR
	 * @return true si un obstacle est devant (la couche a commandé les moteurs)
	 */
	private boolean avoidanceLayer(double[] ps) {
		if (!isFrontBlocked(ps)) {
			return false;  // rien devant : on laisse la main aux couches du dessous
		}

		double rightFront = ps[0] + ps[1];
		double leftFront = ps[6] + ps[7];
		// Côtés où un capteur dépasse le seuil : c'est ce qui dit où est l'obstacle
		boolean rightBlocked = ps[0] > IR_THRESHOLD || ps[1] > IR_THRESHOLD;
		boolean leftBlocked = ps[6] > IR_THRESHOLD || ps[7] > IR_THRESHOLD;
		double followedSideValue = followRightWall ? ps[2] : ps[5];
		boolean turnLeft;
		if (followedSideValue > WALL_DETECTION_THRESHOLD) {
			// Le robot longe le mur suivi et l'avant est bloqué : angle rentrant.
			// On tourne toujours à l'opposé du mur suivi (règle de la main droite
			// ou gauche). Comparer les capteurs avant ne suffit pas : si le robot
			// arrive légèrement tourné vers l'extérieur, le mur de face paraît plus
			// proche à l'opposé et le robot tournait vers le coin, où il se coinçait.
			turnLeft = followRightWall;
			// Un angle rentrant prouve que le mur suivi est relié à un autre mur :
			// ce n'est pas un îlot, on remet le compteur de contournements à zéro.
			wrapCount = 0;
		} else if (rightBlocked != leftBlocked) {
			// Obstacle d'un seul côté (arrivée en biais sur un mur) : on s'en écarte
			// toujours. Sans cette règle, la diagonale seule (ex. ps6 = 120, ps7 = 67)
			// donnait un écart gauche/droite proche de SIDE_MARGIN : selon le bruit,
			// le robot tournait à droite un pas, puis le départage du dessous le
			// renvoyait vers le mur au pas suivant, et il restait figé.
			turnLeft = rightBlocked;
		} else if (rightFront - leftFront > SIDE_MARGIN) {
			turnLeft = true;              // obstacle nettement à droite : on s'en écarte
		} else if (leftFront - rightFront > SIDE_MARGIN) {
			turnLeft = false;             // obstacle nettement à gauche : on s'en écarte
		} else {
			// Obstacle en face (les deux côtés bloqués à peu près autant) : sans
			// départage, le sens pouvait changer d'un pas à l'autre. Le sens reste
			// ensuite stable : en tournant à gauche, l'obstacle passe à droite, donc
			// les règles du dessus confirment le même sens.
			turnLeft = followRightWall;
		}
		// Après une bascule du côté suivi, l'ancien mur est du côté non suivi : le
		// robot s'en écarte au lieu de tourner vers lui (ce qui faisait un demi-tour).

		if (turnLeft) {
			move(-ROTATION_SPEED, ROTATION_SPEED);   // rotation sur place vers la gauche
		} else {
			move(ROTATION_SPEED, -ROTATION_SPEED);   // rotation sur place vers la droite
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
	 * C1 Suivi de mur : active si un mur est détecté sur le côté suivi (ps2 à
	 * droite, ps5 à gauche). Le robot avance en gardant une distance à peu près
	 * constante au mur : régulateur proportionnel sur l'écart entre la valeur du
	 * capteur latéral et la consigne WALL_SETPOINT.
	 * Le capteur diagonal du même côté (ps1 à droite, ps6 à gauche) s'ajoute à
	 * l'écart : il augmente dès que le robot pointe vers le mur, ce qui permet de
	 * corriger l'angle avant que l'avant ne soit bloqué et que C3 reprenne la main.
	 * Les angles rentrants (mur devant) sont gérés par C3, qui est au-dessus.
	 * Détection d'îlot : après ISLAND_WRAP_COUNT contournements sans angle
	 * rentrant, le côté suivi change pour ne pas tourner indéfiniment autour
	 * d'un mur isolé.
	 * @param ps valeurs des 8 capteurs IR
	 * @return true si un mur est vu du côté suivi (la couche a commandé les moteurs)
	 */
	private boolean wallFollowingLayer(double[] ps) {
		double sideValue = followRightWall ? ps[2] : ps[5];
		double diagonalValue = followRightWall ? ps[1] : ps[6];
		if (sideValue < WALL_DETECTION_THRESHOLD) {
			// Le mur suivi n'est plus vu. Si on le voyait il y a peu, c'est qu'on
			// vient de dépasser son extrémité : on le contourne en tournant vers le
			// côté suivi (règle de la main droite ou gauche). Sinon, on est en
			// terrain dégagé et on laisse la main à l'exploration.
			if (stepsSinceWall >= secondsToSteps(WRAP_TIME)) {
				return false;
			}
			stepsSinceWall++;
			// Arc de cercle : la roue côté mur va moins vite que l'autre
			if (followRightWall) {
				move(WALL_SPEED, WRAP_INNER_SPEED);   // on tourne à droite, autour du bout du mur
			} else {
				move(WRAP_INNER_SPEED, WALL_SPEED);   // on tourne à gauche
			}
			return true;
		}
		// Mur retrouvé après un contournement d'au moins MIN_WRAP_TIME : on le compte.
		// (stepsSinceWall vaut WRAP_TIME quand le contournement a échoué ou qu'il n'y
		// en avait pas, ce cas n'est donc pas compté.)
		if (stepsSinceWall >= secondsToSteps(MIN_WRAP_TIME)
				&& stepsSinceWall < secondsToSteps(WRAP_TIME)) {
			wrapCount++;
			if (wrapCount >= ISLAND_WRAP_COUNT) {
				// Que des virages vers le mur, jamais d'angle rentrant : le robot
				// tourne autour d'un îlot. On change de côté suivi : l'îlot passe du
				// côté non suivi et C0 emmène le robot plus loin.
				wrapCount = 0;
				switchFollowedSide();
				return false;
			}
		}
		stepsSinceWall = 0;  // mur vu : on le suit normalement

		// error > 0 : trop près du mur (la valeur IR augmente quand on s'approche)
		// ou orienté vers lui (la diagonale dépasse sa valeur de repos).
		// Robot parallèle au mur : la diagonale reste au repos et ne change rien.
		double error = (sideValue - WALL_SETPOINT)
				+ DIAGONAL_WEIGHT * (diagonalValue - IR_REST_VALUE);
		double correction = Math.max(-MAX_WALL_CORRECTION,
				Math.min(MAX_WALL_CORRECTION, WALL_GAIN * error));

		if (followRightWall) {
			// mur à droite : trop près -> roue droite plus rapide -> on tourne à gauche (on s'écarte)
			move(WALL_SPEED - correction, WALL_SPEED + correction);
		} else {
			// mur à gauche : symétrique, trop près -> on tourne à droite
			move(WALL_SPEED + correction, WALL_SPEED - correction);
		}
		return true;
	}

	/**
	 * Minuteur de C1 : change le côté suivi après SIDE_SWITCH_TIME secondes sans
	 * voir la cible. Sans cela, le robot ferait toujours le tour du même mur et ne
	 * passerait jamais près d'un bloc de murs isolé du mur extérieur.
	 * @param target la cible reconnue par la caméra, ou null
	 */
	private void updateFollowedSide(CameraRecognitionObject target) {
		if (target != null) {
			stepsWithoutTarget = 0;  // cible vue : on remet le minuteur à zéro
			return;
		}
		stepsWithoutTarget++;
		// conversion secondes -> pas : un pas dure timeStep millisecondes
		if (stepsWithoutTarget * timeStep >= SIDE_SWITCH_TIME * 1000) {
			switchFollowedSide();
			stepsWithoutTarget = 0;
		}
	}

	/**
	 * Change le côté suivi (appelé par le minuteur T_SWITCH et à la fin de C4).
	 * Le contournement en cours est annulé : il concernait l'ancien mur, et sans
	 * cela le robot partirait en arc de cercle vers un côté où il n'y a rien.
	 */
	private void switchFollowedSide() {
		followRightWall = !followRightWall;
		stepsSinceWall = secondsToSteps(WRAP_TIME);
	}

	/**
	 * Mesures : ajoute une ligne décrivant l'essai à la fin du fichier
	 * resultats/resultats.csv du projet (créé avec sa ligne d'en-tête s'il
	 * n'existe pas). Format français : séparateur « ; » et virgule décimale,
	 * pour que le fichier s'ouvre directement dans Excel ou LibreOffice.
	 * @param success true si la cible a été atteinte, false si le temps est écoulé
	 */
	private void saveResult(boolean success) {
		int totalSteps = 0;
		for (int steps : stepsPerLayer) {
			totalSteps += steps;
		}
		// Nom du monde sans le dossier ni l'extension, ex. « obstacles_challenge_w1 »
		String world = Paths.get(getWorldPath()).getFileName().toString().replace(".wbt", "");

		StringBuilder line = new StringBuilder();
		line.append(world);
		line.append(';').append(success ? 1 : 0);
		line.append(';').append(String.format(Locale.FRANCE, "%.2f", getTime()));
		// Part du temps passé dans chaque couche, en %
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
