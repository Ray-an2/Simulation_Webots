import java.util.ArrayList;
import java.util.Collections;
import java.util.Locale;
import java.util.List;
import java.util.HashMap;
import java.util.Map;

import com.cyberbotics.webots.controller.Camera;
import com.cyberbotics.webots.controller.CameraRecognitionObject;
import com.cyberbotics.webots.controller.DistanceSensor;
import com.cyberbotics.webots.controller.Emitter;
import com.cyberbotics.webots.controller.LED;
import com.cyberbotics.webots.controller.Motor;
import com.cyberbotics.webots.controller.PositionSensor;
import com.cyberbotics.webots.controller.Receiver;
import com.cyberbotics.webots.controller.Robot;


/**
 * Niveau d'autonomie 3 - version COGNITIVE.
 * Boucle : PERCEPTION (IR, caméra) -> COMMUNICATION (radio : contenu + direction + force du signal)
 *          -> DECISION (machine à états) -> ACTION.
 * Etats : INIT, EXPLORER, OBSTACLE, APPROCHER, REJOINDRE, ARRIVE.
 * Priorités (haut -> bas) : ARRIVE > OBSTACLE > cible visible/mémorisée (APPROCHER) > balise radio (REJOINDRE) > EXPLORER.
 * Communication : message unique "STAT;id;statut[;R;delta;dist]" répété toutes les PERIODE_MSG pas.
 *   statut : E explore, C a vu la cible, A arrivé. Les 3 champs optionnels sont l'INTENTION d'un robot en APPROCHER :
 *   rayon de l'anneau visé, angle (T->moi vers T->créneau) et distance restante, tous indépendants des repères odométriques.
 * Coordination : allocation de secteurs d'exploration par rang d'identifiant ; réservation de créneaux avec négociation
 *   (le plus proche du créneau l'emporte, puis l'id le plus petit) ; seuil d'arrêt élargi quand un anneau est plein.
 * La position relative d'un voisin vient du signal radio (distance = 1/sqrt(force), direction), sans repère commun.
 */
public class AutonomyThree extends Robot {
	private int timeStep;
	private DistanceSensor[] distanceSensor;	
	private Motor leftMotor;
	private Motor rightMotor;
	private PositionSensor leftMotorSensor;
	private PositionSensor rightMotorSensor;
	private double encoder_unit=159.23;
	private Odometry odometry;	
	private Camera camera;
	private Emitter emitter;
	private Receiver receiver;
	private LED[] leds;


	/* ===== Etats ===== */
	private enum State { INIT, EXPLORER, OBSTACLE, APPROCHER, REJOINDRE, ARRIVE }
	private enum ObsState { EVALUER, TOURNER, RETURN, AVANCER }

	/* ===== Paramètres ===== */
	private static final double SEUIL_OBS      = 150;   // IR : obstacle "proche" (avant)
	private static final double SEUIL_COTE     = 140;   // IR : obstacle sur le côté (ps2 / ps5)
	private static final double SEUIL_RALENTI  = 100;   // IR : on ralentit avant d'atteindre SEUIL_OBS
	private static final double CAM_X          = 0.03;  // m : caméra en avant du centre du robot (à vérifier)
	private static final double D_ARRIVEE      = 0.08;  // m (depuis le centre) : arrêt, zone superviseur = carré +-0,25
        	private static final double D_ARR_MAX = 0.12; // plafond de la distance d'arrêt
	private static final double R_ANNEAU1      = D_ARRIVEE;  // m : 1er anneau de créneaux autour de la cible
	private static final double R_ANNEAU2      = D_ARRIVEE + 0.02;  // m : 2e anneau (si le 1er est plein)
	private static final double R_ANNEAU3      = D_ARRIVEE + 0.035;  // m : 3e anneau (si les deux premiers sont pleins)
	private static final double R_CIBLE       = 0.055;  // m : on ne s'approche jamais plus près du centre de la cible (contact ~0,067 : robot 0,037 + cible ~0,03)
	private static final double R_CONTACT     = 0.08; // m : voisin plus proche que ça devant = contact, interdiction de pousser
	private static final double SEUIL_CONTACT  = 350;   // IR : au-delà, c'est un contact réel même avec un robot voisin
	private static final double R_CONTOURNE    = 0.20;  // m : on commence à contourner un robot ARRIVÉ placé sur la trajectoire
	private static final double R_PASSAGE      = 0.09;  // m : écart latéral en dessous duquel il gêne la trajectoire
	private static final int    T_SCAN         = 160;    // pas entre deux tours complets en EXPLORER (64 ms par pas)
	private static final double R_VOISIN       = 0.12;  // m : un robot (radio) plus près que ça devant = voisin, pas un mur
	private static final int    T_ALLOC        = 8;     // pas avant d'allouer les secteurs d'exploration (tous les robots se sont annoncés)
	private static final int    CAP_ANNEAU     = 5;     // robots arrivés que contient un anneau : au-delà on élargit l'arrêt
	private static final double R_LIBRE        = 0.085;  // m : un créneau est libre si aucun robot arrivé à moins de ça
	private static final int    N_CONFIRM      = 2;     // pas consécutifs sous D_ARRIVEE avant de s'arrêter
	private static final int    T_PATIENCE     = 150;   // pas sans progrès vers le créneau avant de changer de créneau
	private static final int    T_MEM          = 600;   // pas pendant lesquels la position mémorisée de la cible reste valable
	private static final double R_SEP          = 0.10;  // m : distance de séparation entre robots (diamètre = 0,074)
	private static final double R_FREIN        = 0.09;  // m : voisin devant plus près que ça => on ralentit
	private static final double R_SCAN         = 0.30;  // m : proche de la balise => scan 360° puis contournement
	private static final double K_SEP          = 1.5;   // poids de la séparation
	private static final int    PERIODE_MSG    = 4;     // pas entre deux messages (4 x 64 ms)
	private static final int    TTL_VOISIN     = 40;    // pas avant d'oublier un voisin silencieux
	private static final int    TTL_CIBLE      = 60;    // pas pendant lesquels on reste 'C' après avoir perdu la cible de vue
	private static final int    K_LIBRE        = 12;    // pas libres avant de sortir d'OBSTACLE
	private static final int    K_LIBRE_REJ    = 35;    // idem si on rejoignait une balise (longe l'obstacle plus longtemps)
	private static final int    T_MAX          = 60;    // pas max en TOURNER avant demi-tour
	private static final double V_EXPLORE      = 60;
	private static final double V_APPROCHE     = 50;
	private static final double V_PIVOT        = 40;
	private static final double K_STEER        = 50;
	private static final double ERR_PIVOT      = 0.8;
	private static final double ANGLE_OR       = 2.39996323;  // 137,5 deg : répartit les caps sans connaître N
	private static final boolean DEBUG         = true;

	/* ===== Mémoire ===== */
	private State state = State.INIT;
	private State previousState = State.EXPLORER;
	private ObsState obsState = ObsState.EVALUER;
	private int id = -1;
	private int stepCount = 0;
	private char statut = 'E';                       // statut diffusé : E / C / A
	private final Map<Integer, Voisin> voisins = new HashMap<>();
	private double cap;                              // cap d'exploration (repère odométrique)
	private int dernierPasCible = -1000;
	private int stepsInObstacle = 0, freeSteps = 0, turnDir = 1;
	private double turnAcc = 0, lastTheta = 0;
	private double scanAcc = 0, scanLast = 0;
	private int tangentSteps = 0, turnSide = 1;
	private double stuckX = 0, stuckY = 0;
	private int transSteps = 0;                      // pas avec translation commandée dans la fenêtre courante

	/* ===== Cible mémorisée (repère odométrique du robot) et créneau visé ===== */
	private double tMemX, tMemY;
	private boolean tMemValid = false;
	private int tMemStep = -1000;
	private double goalX, goalY;
	private boolean goalValide = false;
	private double goalR = R_ANNEAU3;                // rayon de l'anneau du créneau visé
	private boolean balayage = false;                // tour complet en cours (EXPLORER)
	private double balayageAcc = 0, balayageLast = 0;
	private int prochainScan = 30;
	private boolean capAlloue = false;               // secteur d'exploration déjà alloué ?
	private double goalDelta = 0;                    // angle (T->moi) vers (T->créneau), indépendant de tout repère : transmis aux autres
	private int nArrives = 0;                        // robots arrivés connus (radio)
	private int patienceCount = 0;
	private double dGoalCur = Double.MAX_VALUE;
	private int slotShift = 0, progStep = 0, esquive = 0, confirmArrive = 0;
	private double progBest = Double.MAX_VALUE, escapeDir = 0, rawX, rawY, rawZ;

	/* ===== Perceptions du pas courant ===== */
	private boolean obstacleProche, devantBloque, gaucheBloque, droiteBloque, cotesProches, voisinProche;
	private double frontMaxVal = 0;
	private String objsDbg = "";
	private double sumGauche, sumDroite, facteurVitesse = 1.0;
	private CameraRecognitionObject target;
	private double targetDist = Double.MAX_VALUE, targetBearing = 0;

	public AutonomyThree() {
		timeStep = 64;  // set the control time step
				
		odometry = new Odometry(); // to compute a relative position (if needed)
				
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

		//  WiFi communication
		emitter=getEmitter("emitter");
		receiver=getReceiver("receiver");
		receiver.enable(timeStep);

		// Actuators initialization
		// Motors
		leftMotor = this.getMotor("left wheel motor");
		rightMotor = this.getMotor("right wheel motor");
		leftMotor.setPosition(Double.POSITIVE_INFINITY);
		rightMotor.setPosition(Double.POSITIVE_INFINITY);
		leftMotor.setVelocity(0.0);
		rightMotor.setVelocity(0.0);

		// Motor sensors : to compute relative position
		leftMotorSensor = this.getPositionSensor("left wheel sensor");
		rightMotorSensor = this.getPositionSensor("right wheel sensor");
		leftMotorSensor.enable(timeStep);
		rightMotorSensor.enable(timeStep);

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
	 * Boucle principale : PERCEPTION -> COMMUNICATION -> DECISION -> ACTION
	 */
	public void run() {
		initLocalisation();

		while (step(timeStep) != -1) {
			stepCount++;
			localise(false);                 // odométrie
			readMessages();                  // vide TOUTE la boîte + relève direction/force du signal
			perceive();                      // IR + caméra
			updateStatusFromState();
			sendHeartbeat();                 // message périodique (robustesse aux pertes)

			if (state == State.ARRIVE) {     // état absorbant : reste immobile et continue d'émettre
				actArrive();
				continue;
			}
			updateState();
			detectStuck();

			switch (state) {
			case EXPLORER:   actExplorer();   break;
			case OBSTACLE:   actObstacle();   break;
			case APPROCHER:  actApprocher();  break;
			case REJOINDRE:  actRejoindre();  break;
			default: break;
			}
		}
	}

	/* ================= COMMUNICATION ================= */

	/** Ce que ce robot sait d'un voisin, déduit d'un message radio : "où" (direction+distance) et "quoi" (statut) */
	private static class Voisin {
		char statut;          // 'E' explore, 'C' a vu la cible, 'A' arrivé
		double r;             // distance (m) déduite de la force du signal : s = 1/r^2
		double bearing;       // angle (rad) dans le repère du robot, > 0 = à gauche
		int vuAuPas;          // dernier pas où un message a été reçu
		boolean intention;    // le voisin annonce le créneau qu'il vise ?
		double iR, iDelta, iDist;   // rayon de l'anneau, angle (T->lui) vers (T->créneau), distance restante au créneau
	}

	/**
	 * Lit TOUS les messages en attente. Pour chaque paquet on relève, AVANT nextPacket() :
	 * le contenu, la direction de l'émetteur et la force du signal (=> position relative de l'émetteur).
	 * Format : "STAT;id;statut"
	 */
	private void readMessages() {
		while (receiver.getQueueLength() > 0) {
			byte[] data = receiver.getData();
			double s = receiver.getSignalStrength();
			double[] dir = receiver.getEmitterDirection();
			receiver.nextPacket();
			if (data == null || dir == null) continue;

			String[] p = new String(data).split(";");
			if (p.length < 3 || !p[0].equals("STAT")) continue;
			int from;
			try { from = Integer.parseInt(p[1].trim()); } catch (NumberFormatException e) { continue; }
			if (from == id || p[2].isEmpty()) continue;
			if (Double.isNaN(dir[0]) || Double.isNaN(dir[1]) || s <= 0 || Double.isInfinite(s)) continue;

			Voisin v = voisins.get(from);
			if (v == null) { v = new Voisin(); voisins.put(from, v); }
			v.statut  = p[2].charAt(0);
			v.r       = 1.0 / Math.sqrt(s);
			v.bearing = Math.atan2(dir[1], dir[0]);
			v.vuAuPas = stepCount;
			v.intention = false;
			if (p.length >= 6) {
				try {
					v.iR = Double.parseDouble(p[3]); v.iDelta = Double.parseDouble(p[4]); v.iDist = Double.parseDouble(p[5]);
					v.intention = true;
				} catch (NumberFormatException e) { /* message sans intention exploitable */ }
			}
		}
	}

	/** Statut annoncé aux autres : A = arrivé, C = a vu la cible (récemment), E = explore */
	private void updateStatusFromState() {
		if (state == State.ARRIVE) statut = 'A';
		else if (target != null || state == State.APPROCHER || stepCount - dernierPasCible <= TTL_CIBLE) statut = 'C';
		else statut = 'E';
	}

	/** Émet périodiquement le statut (la répétition compense les messages perdus ou lus en retard) */
	private void sendHeartbeat() {
		if (id < 0) return;
		if ((stepCount + id) % PERIODE_MSG != 0) return;   // décalage par id : évite que tous émettent au même pas
		String msg = "STAT;" + id + ";" + statut;
		if (statut != 'A' && state == State.APPROCHER && goalValide && dGoalCur < Double.MAX_VALUE)   // INTENTION : créneau visé
			msg += ";" + String.format(Locale.US, "%.3f;%.3f;%.3f", goalR, goalDelta, dGoalCur);
		broadcastMessage(msg);
	}

	/** Oublie les voisins silencieux depuis trop longtemps */
	private void purgeVoisins() {
		voisins.values().removeIf(v -> stepCount - v.vuAuPas > TTL_VOISIN);
	}

	/** Meilleure balise : voisin 'A' (arrivé) ou 'C' (a vu la cible) le plus proche, ou null */
	private Voisin meilleureBalise() {
		Voisin best = null;
		for (Voisin v : voisins.values()) {
			if (v.statut != 'A' && v.statut != 'C') continue;
			if (best == null || v.r < best.r) best = v;
		}
		return best;
	}

	/* ================= PERCEPTION ================= */

	private void perceive() {
		purgeVoisins();
		voisinProche = false;                                   // un robot (radio) tout proche devant : ce n'est pas un mur
		nArrives = 0;
		for (Voisin v : voisins.values()) {
			if (v.r < R_VOISIN && Math.abs(v.bearing) < 1.3) voisinProche = true;
			if (v.statut == 'A') nArrives++;
		}
		double[] ps = readDistanceSensorValues();
		// ps0,ps1 : avant-droit ; ps2 : droite ; ps5 : gauche ; ps6,ps7 : avant-gauche
		double frontMax = Math.max(Math.max(ps[0], ps[1]), Math.max(ps[6], ps[7]));
		frontMaxVal = frontMax;
		devantBloque   = Math.max(ps[0], ps[7]) > SEUIL_OBS;
		droiteBloque   = Math.max(ps[1], ps[2]) > SEUIL_OBS;
		gaucheBloque   = Math.max(ps[5], ps[6]) > SEUIL_OBS;
		cotesProches   = Math.max(ps[2], ps[5]) > SEUIL_COTE;
		obstacleProche = frontMax > SEUIL_OBS;
		facteurVitesse = frontMax > SEUIL_RALENTI ? 0.6 : 1.0;          // ralentit à l'approche
		sumDroite = ps[0] + ps[1] + ps[2];
		sumGauche = ps[7] + ps[6] + ps[5];

		List<CameraRecognitionObject> detected = cameraDetection();
		target = targetDetected(detected);
		if (target != null) {
			double[] p = target.getPosition();
			targetBearing = Math.atan2(p[1], p[0] + CAM_X);
			targetDist = Math.hypot(p[0] + CAM_X, p[1]);                  // distance depuis le CENTRE du robot
			dernierPasCible = stepCount;
			rawX = p[0]; rawY = p[1]; rawZ = p.length > 2 ? p[2] : 0;        // mesure brute (diagnostic)
			if (DEBUG && targetDist < 0.25) {                                  // tout ce que la caméra reconnaît (diagnostic)
				StringBuilder sb = new StringBuilder();
				for (CameraRecognitionObject o : detected) {
					double[] q = o.getPosition();
					sb.append(o.getModel()).append('(').append(String.format("%.2f;%.2f", q[0], q[1])).append(") ");
				}
				objsDbg = sb.toString();
			}
			if (targetDist < 1.5) {                                            // mémorise la cible dans MON repère odométrique
				Double[] me = getPosition();
				double th = odometry.getTheta();
				double tx = p[0] + CAM_X, ty = p[1];
				tMemX = me[0] + tx * Math.cos(th) - ty * Math.sin(th);
				tMemY = me[1] + tx * Math.sin(th) + ty * Math.cos(th);
				tMemValid = true;
				tMemStep = stepCount;
			}
		} else {
			targetDist = Double.MAX_VALUE;
		}
	}

	/* ================= DECISION ================= */

	private void updateState() {
		if (state == State.INIT) {
			String name = getName();                       // "epuck0", "epuck1", ... (superviseur)
			String digits = name.replaceAll("[^0-9]", "");
			id = digits.isEmpty() ? Math.abs(name.hashCode()) % 1000 : Integer.parseInt(digits);
			cap = normAngle(Math.PI / 2 + id * ANGLE_OR);  // caps répartis sans connaître N
			changeState(State.EXPLORER);
			return;
		}

		// Allocation EXPLICITE des secteurs d'exploration : rang de mon id parmi les robots annoncés.
		if (!capAlloue && stepCount >= T_ALLOC) allouerSecteur();

		// G1 : arrivée (tous états). Distance depuis le CENTRE, confirmée sur N_CONFIRM pas consécutifs
		// L'arrêt s'élargit COLLECTIVEMENT : chaque anneau plein (CAP_ANNEAU arrivés connus) repousse le seuil ; la patience reste un secours
		double dArr = Math.min(D_ARR_MAX, D_ARRIVEE + 0.01 + 0.015 * Math.min(2, nArrives / CAP_ANNEAU) + 0.01 * Math.min(patienceCount, 2));
		boolean creneauAtteint = state == State.APPROCHER && goalValide && dGoalCur < 0.04 && targetDist < Math.min(D_ARR_MAX, goalR + 0.015);
		if (target != null && (targetDist < dArr || creneauAtteint)) {
			if (++confirmArrive >= N_CONFIRM) {
				if (DEBUG) System.out.println("[epuck" + id + "] ARRIVE dCentre=" + String.format("%.3f", targetDist)
						+ " raw=(" + String.format("%.3f;%.3f;%.3f", rawX, rawY, rawZ) + ") pas=" + stepCount
						+ " tSim=" + (int) (getTime() * 1000) + "ms nA=" + nArrives + " objets=" + objsDbg);
				changeState(State.ARRIVE);
				return;
			}
		} else {
			confirmArrive = 0;
		}

		boolean balise = meilleureBalise() != null;
		switch (state) {
		case EXPLORER:
			if (obstacleProche)              changeState(State.OBSTACLE);   // G2
			else if (target != null)         changeState(State.APPROCHER);  // G3
			else if (balise)                 changeState(State.REJOINDRE);  // G4 : cible connue par message
			break;

		case APPROCHER:
			if (obstacleProche && (!voisinProche || frontMaxVal > SEUIL_CONTACT)) { changeState(State.OBSTACLE); break; }
			if (!memoireCibleValide()) changeState(balise ? State.REJOINDRE : State.EXPLORER);
			break;

		case REJOINDRE:
			if (obstacleProche)              { changeState(State.OBSTACLE);  break; }
			if (target != null)              { changeState(State.APPROCHER); break; }
			if (!balise)                     changeState(State.EXPLORER);    // plus d'info fraîche
			break;

		case OBSTACLE:
			break;   // sortie gérée par la sous-machine (actObstacle)

		default:
			break;
		}
	}

	private void changeState(State next) {
		if (next == state) return;
		if (DEBUG) System.out.println("[epuck" + id + "] t=" + stepCount + " " + state + " -> " + next
				+ (target != null ? " d=" + String.format("%.2f", targetDist) : ""));
		if (next == State.OBSTACLE) {
			previousState = state;
			obsState = ObsState.EVALUER;
			stepsInObstacle = 0;
			freeSteps = 0;
		}
		if (next == State.APPROCHER) {
			progStep = stepCount; progBest = Double.MAX_VALUE; goalValide = false; esquive = 0; dGoalCur = Double.MAX_VALUE;
		}
		balayage = false;                                    // un tour interrompu est abandonné
		if (next == State.EXPLORER) prochainScan = Math.max(prochainScan, stepCount + 20);
		scanAcc = 0;
		scanLast = odometry.getTheta();
		state = next;
	}

	/** Anti-blocage : moteurs commandés mais odométrie quasi immobile pendant longtemps => demi-tour */
	private void detectStuck() {
		if (state == State.OBSTACLE && obsState == ObsState.RETURN) return;
		Double[] pos = getPosition();
		if (stepCount % 30 == 0) {
			double moved = Math.hypot(pos[0] - stuckX, pos[1] - stuckY);
			if (moved < 0.02 && transSteps >= 20) {     // il a "voulu avancer" mais n'a pas bougé
				if (DEBUG) System.out.println("[epuck" + id + "] t=" + stepCount + " BLOQUE -> demi-tour");
				if (state != State.OBSTACLE) changeState(State.OBSTACLE);   // mémorise previousState
				startDemiTour();
			}
			stuckX = pos[0]; stuckY = pos[1];
			transSteps = 0;
		}
	}

	/* ================= ACTIONS ================= */

	/**
	 * Allocation de secteurs : chaque robot classe les identifiants entendus (le sien compris) et prend le secteur
	 * correspondant à son rang : cap = 2*pi*rang/N'. Valable quand les repères odométriques partagent la même orientation
	 * initiale (superviseur RANDOM=false) ; sinon c'est équivalent à une répartition arbitraire, sans dommage.
	 */
	private void allouerSecteur() {
		List<Integer> ids = new ArrayList<>(voisins.keySet());
		ids.add(id);
		Collections.sort(ids);
		int rang = ids.indexOf(id);
		cap = normAngle(Math.PI / 2 + 2 * Math.PI * rang / ids.size());
		capAlloue = true;
		if (DEBUG) System.out.println("[epuck" + id + "] t=" + stepCount + " SECTEUR " + (rang + 1) + "/" + ids.size());
	}

	/** EXPLORER : cap fixe (golden angle) + séparation entre robots */
	private void actExplorer() {
		double th = odometry.getTheta();
		if (balayage) {                                          // tour complet sur place : champ de vision 360°
			balayageAcc += Math.abs(normAngle(th - balayageLast));
			balayageLast = th;
			if (balayageAcc >= 2 * Math.PI) { balayage = false; prochainScan = stepCount + T_SCAN; }
			else { pivot(1); return; }
		} else if (stepCount >= prochainScan && !obstacleProche) {
			balayage = true; balayageAcc = 0; balayageLast = th;
			pivot(1);
			return;
		}
		steerSep(normAngle(cap - th), V_EXPLORE);
	}

	/**
	 * APPROCHER : la cible est connue (vue ou mémorisée dans MON repère). On ne fonce pas dessus :
	 * on choisit un CRÉNEAU LIBRE sur un anneau autour d'elle (les robots déjà arrivés sont placés
	 * grâce à la radio), puis on s'y rend. Ça répartit les robots tout autour de la cible au lieu de les
	 * faire faire la queue du même côté.
	 */
	private void actApprocher() {
		Double[] me = getPosition();
		double th = odometry.getTheta();
		double dTh = Math.abs(normAngle(th - scanLast));
		scanLast = th;

		if (esquive > 0) {                                   // manœuvre d'évitement après un blocage prolongé
			esquive--;
			steerSep(escapeDir, V_EXPLORE);
			return;
		}
		if (!goalValide || stepCount % 5 == 0) choisirCreneau(me, th);

		double dx = goalX - me[0], dy = goalY - me[1];
		double gx =  Math.cos(th) * dx + Math.sin(th) * dy;   // créneau dans le repère du robot (x avant, y gauche)
		double gy = -Math.sin(th) * dx + Math.cos(th) * dy;
		double dGoal = Math.hypot(gx, gy);
		dGoalCur = dGoal;

		// Chien de garde : pas de progrès depuis longtemps => on change de créneau et on s'écarte un peu
		if (dGoal < progBest - 0.03) { progBest = dGoal; progStep = stepCount; }
		else if (stepCount - progStep > T_PATIENCE) {
			slotShift++;
			patienceCount++;
			progStep = stepCount; progBest = Double.MAX_VALUE; goalValide = false;
			escapeDir = (Math.random() < 0.5 ? 1 : -1) * (0.8 + Math.random() * 0.8);
			esquive = 20;
			if (DEBUG) System.out.println("[epuck" + id + "] t=" + stepCount + " PATIENCE -> nouveau créneau");
			return;
		}

		if (dGoal > 0.05) {
			scanAcc = 0;
			double v = V_APPROCHE * (dGoal < 0.15 ? 0.7 : 1.0);
			if(target != null && targetDist < 0.20) v= Math.min(v,25);
			steerSep(Math.atan2(gy, gx), v);
		} else if (target != null) {
			scanAcc = 0;
			steerSep(targetBearing, 25);                      // créneau atteint : on finit de s'approcher doucement
		} else {                                              // créneau atteint mais cible invisible : scan, sinon mémoire fausse
			scanAcc += dTh;
			if (scanAcc >= 2 * Math.PI) { tMemValid = false; scanAcc = 0; }
			else pivot(1);
		}
	}

	/** Choisit, sur 3 anneaux autour de la cible mémorisée, le créneau libre le plus proche (repère odométrique) */
	private void choisirCreneau(Double[] me, double th) {
		double[] radii = { R_ANNEAU1, R_ANNEAU2, R_ANNEAU3 };
		// Créneaux indisponibles : {x, y, distance restante du réservant (-1 = robot arrivé, toujours bloquant), id}
		List<double[]> arrives = new ArrayList<>();
		for (Map.Entry<Integer, Voisin> e : voisins.entrySet()) {
			Voisin v = e.getValue();
			double nx = me[0] + v.r * Math.cos(th + v.bearing), ny = me[1] + v.r * Math.sin(th + v.bearing);
			if (v.statut == 'A') {
				arrives.add(new double[] { nx, ny, -1, e.getKey() });
			} else if (v.intention) {                               // créneau RÉSERVÉ : reconstruit autour de MA cible mémorisée
				double a0 = Math.atan2(ny - tMemY, nx - tMemX);       // direction T->voisin dans mon repère
				arrives.add(new double[] { tMemX + v.iR * Math.cos(a0 + v.iDelta), tMemY + v.iR * Math.sin(a0 + v.iDelta),
						v.iDist, e.getKey() });
			}
		}

		double best = Double.MAX_VALUE, bx = tMemX, by = tMemY, bR = R_ANNEAU3;
		for (int ring = 0; ring < 3; ring++) {
			for (int j = 0; j < 18; j++) {
				double a = Math.toRadians(20.0 * j + 7.0 * slotShift);
				double cx = tMemX + radii[ring] * Math.cos(a), cy = tMemY + radii[ring] * Math.sin(a);
				boolean libre = true;
				double pen = 0;
				double dMoi = Math.hypot(cx - me[0], cy - me[1]);
				for (double[] q : arrives) {
					if (Math.hypot(cx - q[0], cy - q[1]) < R_LIBRE) {
						// négociation : un arrivé bloque toujours ; un réservant bloque s'il est plus proche du créneau que moi
						// (à égalité à 2 cm près, l'id le plus petit l'emporte)
						boolean bloque = q[2] < 0 || q[2] < dMoi - 0.02 || (Math.abs(q[2] - dMoi) <= 0.02 && q[3] < id);
						if (bloque) { libre = false; break; }
					}
					if (q[2] < 0 && distSegment(me[0], me[1], cx, cy, q[0], q[1]) < 0.09) pen += 0.4;   // chemin barré par un arrivé
				}
				if (!libre) continue;
				if (distSegment(me[0], me[1], cx, cy, tMemX, tMemY) < R_CIBLE) pen += 1.0;   // le chemin frôle la cible
				double score = Math.hypot(cx - me[0], cy - me[1]) + pen + ring * 0.1;
				if (score < best) { best = score; bx = cx; by = cy; bR = radii[ring]; }
			}
		}
		goalX = bx; goalY = by; goalR = bR; goalValide = true;
		goalDelta = normAngle(Math.atan2(by - tMemY, bx - tMemX) - Math.atan2(me[1] - tMemY, me[0] - tMemX));
	}

	/** Distance du point (cx,cy) au segment [(px,py);(qx,qy)] */
	private double distSegment(double px, double py, double qx, double qy, double cx, double cy) {
		double vx = qx - px, vy = qy - py;
		double l2 = vx * vx + vy * vy;
		double t = (l2 == 0) ? 0 : Math.max(0, Math.min(1, ((cx - px) * vx + (cy - py) * vy) / l2));
		return Math.hypot(cx - (px + t * vx), cy - (py + t * vy));
	}

	private boolean memoireCibleValide() {
		return tMemValid && stepCount - tMemStep < T_MEM;
	}

	/**
	 * REJOINDRE : la cible est connue par message mais pas visible.
	 * On se dirige vers la balise la plus proche (direction radio relevée en direct : aucun repère commun nécessaire).
	 * Une fois proche de la balise sans voir la cible : on tourne sur place (scan 360°), puis on contourne.
	 */
	private void actRejoindre() {
		Voisin b = meilleureBalise();
		if (b == null) { actExplorer(); return; }

		if (b.r < R_SCAN) {
			if (tangentSteps > 0) {                                 // contournement de la balise
				tangentSteps--;
				steerSep(normAngle(b.bearing + Math.PI / 2 * turnSide), V_APPROCHE);
				return;
			}
			// scan sur place
			double th = odometry.getTheta();
			scanAcc += Math.abs(normAngle(th - scanLast));
			scanLast = th;
			if (scanAcc >= 2 * Math.PI) {                           // tour complet sans voir la cible
				scanAcc = 0;
				tangentSteps = 25;
				turnSide = -turnSide;                               // alterne le sens de contournement
			} else {
				pivot(1);
			}
			return;
		}
		scanAcc = 0;
		scanLast = odometry.getTheta();
		steerSep(b.bearing, V_APPROCHE);
	}

	/** ARRIVE : stop, LED, statut 'A' diffusé périodiquement (le robot reste une balise pour les autres) */
	private void actArrive() {
		move(0, 0);
		setLED(8, true);
		setLED(9, true);
	}

	/** OBSTACLE : EVALUER -> TOURNER / RETURN -> AVANCER -> (EVALUER | sortie) */
	private void actObstacle() {
		stepsInObstacle++;

		switch (obsState) {
		case EVALUER:
			if (devantBloque && gaucheBloque && droiteBloque) {
				startDemiTour();
			} else {
				turnDir = (sumGauche > sumDroite) ? -1 : +1;
				obsState = ObsState.TOURNER;
			}
			actObstacle();
			return;

		case TOURNER:
			if (!obstacleProche && !cotesProches) {
				obsState = ObsState.AVANCER;
				freeSteps = 0;
			} else if (stepsInObstacle > T_MAX) {
				startDemiTour();
			} else {
				pivot(turnDir);
			}
			return;

		case RETURN:
			turnAcc += Math.abs(normAngle(odometry.getTheta() - lastTheta));
			lastTheta = odometry.getTheta();
			if (turnAcc >= Math.PI - 0.15) {
				obsState = ObsState.AVANCER;
				freeSteps = 0;
			} else {
				pivot(turnDir);
			}
			return;

		case AVANCER:
			if (obstacleProche) {
				freeSteps = 0;
				obsState = ObsState.EVALUER;
				move(0, 0);
			} else {
				double v = V_EXPLORE * facteurVitesse;
				steerSep(0, v);                                      // tout droit + séparation
				freeSteps++;
				int kLibre = (previousState == State.REJOINDRE) ? K_LIBRE_REJ : K_LIBRE;
				if (freeSteps >= kLibre) {
					cap = normAngle(odometry.getTheta() + (Math.random() - 0.5) * 0.6);
					changeState(previousState);
				}
			}
			return;
		}
	}

	private void startDemiTour() {
		obsState = ObsState.RETURN;
		turnAcc = 0;
		lastTheta = odometry.getTheta();
		stepsInObstacle = 0;
		turnDir = (sumGauche > sumDroite) ? -1 : +1;
	}

	/* ================= DEPLACEMENT ================= */

	private void pivot(int dir) {
		move(-dir * V_PIVOT, dir * V_PIVOT);
	}

	/**
	 * Avance vers un cap relatif "err" (rad, > 0 = à gauche) en ajoutant la SÉPARATION entre robots :
	 * chaque voisin à moins de R_SEP repousse (comme la règle de séparation des Boids), avec une
	 * composante tangentielle fixe (on contourne toujours du même côté => pas de blocage face à face).
	 * Un voisin 'A' (arrivé) est un obstacle fixe : on s'en écarte mais on ne l'attend pas.
	 */
	private void steerSep(double err, double speed) {
		double dx = Math.cos(err), dy = Math.sin(err);
		double rx = 0, ry = 0, vMul = 1.0;
		for (Voisin v : voisins.values()) {
			if (v.r >= R_SEP) continue;
			double w = (R_SEP - v.r) / R_SEP;
			double ax = -Math.cos(v.bearing), ay = -Math.sin(v.bearing);   // direction qui s'éloigne du voisin
			rx += w * (ax - 0.6 * ay);                                      // + composante tangentielle
			ry += w * (ay + 0.6 * ax);
			if (v.r < R_FREIN && Math.abs(v.bearing) < 0.7) vMul = Math.min(vMul, 0.5);   // voisin devant : ralentir
		}
		if (target != null && targetDist < R_CIBLE) {          // trop près de la cible : on recule franchement
			double w = 2.0 * (R_CIBLE - targetDist) / R_CIBLE;
			rx += w * (-Math.cos(targetBearing));
			ry += w * (-Math.sin(targetBearing));
			vMul = Math.min(vMul, 0.5);
		}
		dx += K_SEP * rx;
		dy += K_SEP * ry;

		// Robots ARRIVÉS = obstacles fixes : contournement ANTICIPÉ. Un arrivé devant, sur la trajectoire,
		// dévie la direction voulue du côté opposé à son décalage, de plus en plus fort à mesure qu'on approche.
		for (Voisin v : voisins.values()) {
			if (v.statut != 'A' || v.r > R_CONTOURNE || Math.cos(v.bearing) < 0.5) continue;
			double nx = Math.cos(v.bearing), ny = Math.sin(v.bearing);
			if (Math.abs(v.r * ny) > R_PASSAGE) continue;                 // décalé sur le côté : ne gêne pas
			double wk = 1.2 * (R_CONTOURNE - v.r) / R_CONTOURNE;
			dx += wk * (ny >= 0 ? ny : -ny);
			dy += wk * (ny >= 0 ? -nx : nx);
		}

		// Interdiction de POUSSER un robot : voisin devant et au contact => on retire de la direction voulue
		// la composante qui va vers lui (on glisse le long de lui, côté droit) et on ralentit.
		boolean contact = false;
		for (Voisin v : voisins.values()) {
			if (v.r >= R_CONTACT || Math.cos(v.bearing) < 0.2) continue;
			double nx = Math.cos(v.bearing), ny = Math.sin(v.bearing);
			double dot = dx * nx + dy * ny;
			if (dot > 0) { dx -= dot * nx; dy -= dot * ny; dx += 0.3 * ny; dy -= 0.3 * nx; }
			contact = true;
		}
		if (contact) {
			vMul = Math.min(vMul, 0.4);
			if (Math.hypot(dx, dy) < 1e-3) { dx = 0; dy = -1; }
		}
		steer(Math.atan2(dy, dx), speed * vMul * facteurVitesse);
	}

	private void steer(double err, double speed) {
		if (Math.abs(err) > ERR_PIVOT) {
			move(err > 0 ? -V_PIVOT : V_PIVOT, err > 0 ? V_PIVOT : -V_PIVOT);
		} else {
			double corr = (err / ERR_PIVOT) * K_STEER;
			move(clamp(speed - corr), clamp(speed + corr));
			transSteps++;
		}
	}

	private double clamp(double v) { return Math.max(-100, Math.min(100, v)); }

	private double normAngle(double a) {
		while (a > Math.PI)   a -= 2 * Math.PI;
		while (a <= -Math.PI) a += 2 * Math.PI;
		return a;
	}

	/**
	 * Initialisation of the computation of the relative position of the robot
	 */
	private void initLocalisation() {		
		step(timeStep);
		odometry.track_start_pos(encoder_unit * leftMotorSensor.getValue(), encoder_unit * rightMotorSensor.getValue());
		odometry.setX(0);
		odometry.setY(0);
		odometry.setTheta(Math.PI/2);		
	}
	
	
	/**
	 * To call to compute in real time its own relative position 
	 * @param print : true if the relative position must be printed in the console 
	 */
	protected void localise(boolean print) {
		odometry.track_step_pos(encoder_unit * leftMotorSensor.getValue(), encoder_unit * rightMotorSensor.getValue());
		if(print) {
			Double[] pos=getPosition();
			System.out.println("Position : "+pos[0]+","+pos[1]);
		}
	}

	
	/**
	 * Get the computed relative position of the robot (x;y)
	 * The starting point is always (0;0)
	 * @return
	 */
	protected Double[] getPosition() {
		return new Double[] {odometry.getX(),odometry.getY()};
	}
	
	/**
	 * Move towards a position (xObj;yObj) within the relative coordinate system of the robot
	 * @param xObj
	 * @param yObj
	 * @param left power of the left motor
	 * @param right power of the right motor
	 */
	@SuppressWarnings("unused")
	private void moveTowards(Double xObj, Double yObj, double left, double right) {
		double theta_goal=0;
		double eps=0.05;
		boolean error=false;
		if(Math.abs(odometry.getX() - xObj) < eps) {
			if(Math.abs(odometry.getY() - yObj) < eps) {
				error=true;
				System.err.println("Erreur de localisation : ("+odometry.getX()+","+odometry.getY()+") --> ("+xObj+","+yObj+")");
			}
			else if(odometry.getY()>yObj) {
				theta_goal=3*Math.PI/2;
			}
			else {
				theta_goal=Math.PI/2;
			}

		}
		else if(odometry.getX() > xObj) {
			if(Math.abs(odometry.getY() - yObj) < eps) {
				theta_goal=Math.PI;
			}
			else if(odometry.getY()>yObj) {
				theta_goal=(5*Math.PI/4);
			}
			else {
				theta_goal=3*Math.PI/4;
			}
		}
		else {
			if(Math.abs(odometry.getY() - yObj) < eps) {
				theta_goal=0;
			}
			else if(odometry.getY()>yObj) {
				theta_goal=(7*Math.PI/4);
			}
			else {
				theta_goal=Math.PI/4;
			}
		}

		if(!error) {
			double mon_theta=odometry.getTheta();

			if(mon_theta > 3 * Math.PI / 2 && theta_goal < Math.PI / 2)
				theta_goal += 2 * Math.PI;
			else if(mon_theta < Math.PI / 2 && theta_goal > 3 * Math.PI / 2)
				mon_theta += 2 * Math.PI;

			if(Math.abs(mon_theta - theta_goal) > eps) {
				if(mon_theta - theta_goal > theta_goal - mon_theta) {				
					move(left,right/2);
				}
				else {								
					move(left/2,right);
				}
			}
			else {
				move(left,right);
			}
		}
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
	 * 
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
	
	/**
	 * 
	 * @param robot another robot detected by the Camera
	 * @return true if this robot has his LED "led8" on, false otherwise
	 */
	@SuppressWarnings("unused")
	private boolean isLightON(CameraRecognitionObject robot) {
		int[] image=camera.getImage();
		boolean detected=false;

		int[] position=robot.getPositionOnImage();
		int width=robot.getSizeOnImage()[0];
		int height=robot.getSizeOnImage()[1];

		int startx=position[0] - (width + 1)/2;
		int starty=position[1] - (height + 1)/2;

		for (int i = 0; i < width; i++) {
			for(int j=0;j< height;j++) {
				int pixel=image[(startx+i)+(camera.getWidth() * (starty+j))];
				if(Camera.pixelGetRed(pixel) >= 254 && 	Camera.pixelGetGreen(pixel) >= 254 && Camera.pixelGetBlue(pixel) < 200) {
					if (detected) return true;
					else detected=true;					
				}
			}
		}
		return false;

	}

	/**
	 * Allows to send a message at all the other robots
	 * @param message
	 */
	protected void broadcastMessage(String message) {
		emitter.send(message.getBytes());
	}

	/**
	 * Check if a message has been received, and flush the pile
	 * @return null if there is no message, a String otherwise
	 */
	protected String checkMailBox() {
		while(receiver.getQueueLength() > 0) {
			byte[] message=receiver.getData();
			receiver.nextPacket();
			if(message != null) {
				return new String(message);	
			}
			else return null;
		}
		return null;
	}


	public static void main(String[] args) {
		AutonomyThree controller = new AutonomyThree();
		controller.run();
	}
	

	/**
	 * Do NOT modify
	 * Private class providing tools to compute a relative position for the robot
	 */
	private class Odometry{
		private double wheel_distance;
		private double wheel_conversion_left;
		private double wheel_conversion_right;
		private double pos_left_prev;
		private double pos_right_prev;
		private double x;
		private double y;
		private double theta;

		private double increments_per_tour = 1000.0;   // from e-puck.org
		private double axis_wheel_ratio = 1.4134;      // from e-puck.org
		private double wheel_diameter_left = 0.0416;   // from e-puck.org
		private double wheel_diameter_right = 0.0416;  // from e-puck.org
		private double scaling_factor = 0.976;         // default is 1

		public Odometry() {
			// TODO Auto-generated constructor stub
		}

		public int track_start_pos(double pos_left, double pos_right) {
			x=0;
			y=0;
			theta =0;

			pos_left_prev=pos_left;
			pos_right_prev=pos_right;

			wheel_distance = axis_wheel_ratio * scaling_factor * (wheel_diameter_left + wheel_diameter_right) / 2;
			wheel_conversion_left = wheel_diameter_left * scaling_factor * Math.PI / increments_per_tour;
			wheel_conversion_right = wheel_diameter_right * scaling_factor * Math.PI / increments_per_tour;

			return 1;
		}

		public void track_step_pos(double pos_left, double pos_right) {
			double delta_pos_left, delta_pos_right;
			double delta_left, delta_right, delta_theta, theta2;
			double delta_x, delta_y;

			delta_pos_left = pos_left - pos_left_prev;
			delta_pos_right = pos_right - pos_right_prev;
			delta_left = delta_pos_left * wheel_conversion_left;
			delta_right = delta_pos_right * wheel_conversion_right;
			delta_theta = (delta_right - delta_left) / wheel_distance;
			theta2 = theta + delta_theta * 0.5;
			delta_x = (delta_left + delta_right) * 0.5 * Math.cos(theta2);
			delta_y = (delta_left + delta_right) * 0.5 * Math.sin(theta2);

			x += delta_x;
			y += delta_y;
			theta += delta_theta;

			if(theta < 0)
				theta +=2 * Math.PI;
			if(theta > 2 * Math.PI)
				theta -=2 * Math.PI;

			pos_left_prev = pos_left;
			pos_right_prev = pos_right;
		}

		public double getX() {
			return x;
		}

		public void setX(double x) {
			this.x = x;
		}

		public double getY() {
			return y;
		}

		public void setY(double y) {
			this.y = y;
		}

		public double getTheta() {
			return theta;
		}

		public void setTheta(double theta) {
			this.theta = theta;
		}
	}
}