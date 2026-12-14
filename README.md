# Rusty — robot auto-bilanciante a due ruote

Rusty è un robot mobile a due ruote coassiali con il baricentro sopra l'asse
delle ruote: un pendolo inverso, instabile per costruzione. Il progetto copre
l'intera catena: descrizione del robot in URDF/Xacro, porting in MuJoCo, ambiente
Gymnasium, addestramento di una policy PPO in due stadi (equilibrio, poi
navigazione verso waypoint) e bringup ROS 2 con Gazebo e RViz2.

[English version of this document](README.en.md)

![Rusty che raggiunge quattro checkpoint in MuJoCo](docs/media/rusty_checkpoints.gif)

*Registrazione della policy addestrata: quattro checkpoint consecutivi raggiunti
in simulazione MuJoCo, riprodotta a 0.5× per mostrare l'equilibrio durante la
corsa. [Video MP4 a piena risoluzione](docs/media/rusty_checkpoints.mp4).*

## In breve

| | |
| --- | --- |
| **Problema** | Un pendolo inverso a due ruote cade in meno di un secondo senza controllo attivo, e accelerare è possibile solo inclinandosi in avanti: equilibrio e movimento competono per la stessa coppia. |
| **Soluzione** | Policy PPO che agisce a 250 Hz su due coppie motrici, addestrata prima per restare in equilibrio e poi affinata per raggiungere waypoint in coordinate mondo. |
| **Risultato** | 100 episodi deterministici di navigazione: 100 % dei goal raggiunti entro 10 cm, 0 cadute, 1.19 s di tempo medio, pitch RMS 25.6° dentro la banda di sicurezza di 30°. |
| **Stack** | ROS 2 Lyrical · ros2_control · Gazebo · MuJoCo 4.1 · Python · C++20 · Stable-Baselines3 (PPO) |

## Cosa fa

- **Equilibrio attivo** in assetto verticale, partendo da pose iniziali casuali
  (posizione, imbardata, pitch e roll, velocità dei giunti) e recuperando dalla
  coppia di avvio.
- **Navigazione verso waypoint** espressi nel frame mondo: l'episodio termina con
  successo quando il robot arriva entro 10 cm dal goal.
- **Doppia veste ROS 2 / MuJoCo**: lo stesso modello meccanico alimenta la
  simulazione Gazebo con `ros2_control` e l'ambiente di reinforcement learning
  in MuJoCo, senza duplicare la descrizione del robot.
- **Valutazione riproducibile**: ogni run registra configurazione, metriche per
  episodio e checkpoint; la selezione della policy consegnata usa 100 episodi
  deterministici più sweep di angoli e distanze (24 angoli a 2 m, distanze da
  0.1 a 3 m).

## Architettura

```mermaid
flowchart LR
    desc["URDF / Xacro<br/>rusty_description"] --> mj["MJCF<br/>rusty_mujoco"]
    desc --> gz["Gazebo + ros2_control<br/>rusty_bringup"]
    mj --> env["Ambiente Gymnasium<br/>osservazione 32 · azione 2"]
    env --> s1["PPO stadio 1<br/>equilibrio"]
    s1 --> s2["PPO stadio 2<br/>navigazione"]
    s2 --> play["Playback MuJoCo<br/>visualize.py · record_demo.py"]
    gz --> rviz["RViz2<br/>TF · odometria"]
```

La stessa osservazione da 32 valori e la stessa azione a due coppie sono usate da
entrambi gli stadi, così lo stadio 2 parte dal checkpoint dello stadio 1 invece
che da zero.

## Risultati misurati

Valutazioni deterministiche registrate, seed fissi, randomizzazione dell'assetto
disattivata.

| Stadio | Episodi | Successo | Pitch RMS | \|pitch\| ≤ 30° | Cadute / 1000 passi | Tempo al goal |
| --- | --- | --- | --- | --- | --- | --- |
| 1 — equilibrio | 20 | — | 0.71° | 100 % | 0.0 | — |
| 2 — navigazione | 100 | 1.00 | 25.6° | 100 % | 0.00 | 1.19 s |

Sweep aggiuntivi della policy consegnata: 24/24 goal a 2 m di raggio su 24
angoli, 8/8 a 0.1 m, 7/8 a 0.5 m, 8/8 a 1, 2 e 3 m. Velocità massima osservata
3.57 m/s sul target di 4 m/s.

## Scelte tecniche

- **Frequenza di controllo 250 Hz.** Fisica a 2 ms con due passi per decisione
  della policy. Un PD di pitch scritto a mano recupera un tilt iniziale di 10° a
  ogni frequenza da 100 Hz in su e cade a 62 Hz: 250 Hz lascia margine.
- **Inerzia del rotore nel modello.** Il MJCF generato dall'URDF ha inerzia e
  smorzamento nulli sulle cerniere delle ruote; con una coppia elevata il solver
  diverge (velocità di cerniera oltre 3000 rad/s). L'ambiente applica a runtime
  `armature = 0.01 kg·m²` e `damping = 0.05 N·m·s/rad`, come un riduttore reale,
  senza modificare i file generati.
- **Limite di pitch a 30° come caduta.** Il telaio resta a 18–23 mm dal suolo
  fino a 80° di inclinazione, quindi il solo contatto non limita l'assetto:
  senza il limite la policy impara a correre inclinata di 35° per accelerare
  di più. Terminare a 30° riporta il comportamento nella banda richiesta.
- **Reward diversa per stadio.** Nello stadio 2 il reward di sopravvivenza per
  passo viene azzerato: mantenerlo rendeva più conveniente restare fermi che
  raggiungere il goal in 500 passi (1750 contro 840 punti).
- **Stato privilegiato, dichiarato.** Velocità del corpo e vettore verso il goal
  vengono dallo stato del free joint in simulazione. Il porting su hardware
  richiede una stima da odometria o localizzazione, con il goal espresso nello
  stesso frame.

## Struttura del repository

| Percorso | Contenuto |
| --- | --- |
| `src/rusty_description/` | URDF/Xacro, mesh, RViz: 5 link, 4 giunti (2 mobili), 2.32 kg |
| `src/rusty_mujoco/` | Modello MJCF, attuatori, sensori, scena di piano |
| `src/rusty_bringup/` | Launch Gazebo + `robot_state_publisher` + RViz2 |
| `src/rusty_controllers/` | Controller LQR di equilibrio concatenabile per `ros2_control` |
| `rusty_training/` | Ambiente Gymnasium, training PPO, valutazione, playback e registrazione video |
| `docs/` | Design del controller LQR, dipendenze, media del progetto |

## Avvio rapido

```bash
# 1. dipendenze Python in .venv
rusty_training/install.sh

# 2. build ROS 2 e simulazione Gazebo
colcon build --base-paths src --cmake-args -DBUILD_TESTING=ON
source install/setup.bash
ros2 launch rusty_bringup rusty_gazebo.launch.xml
```

Avvia il controllo da tastiera in un secondo terminale.

```bash
source install/setup.bash
ros2 run rusty_bringup gazebo_teleop.py
```

```bash
# 3. addestra la policy: prima l'equilibrio, poi la navigazione calda dallo stadio 1
cd rusty_training
python train/train_ppo.py --stage 1 --minutes 60 --envs 16
python train/train_ppo.py --stage 2 --minutes 60 --envs 16

# 4. guarda la policy in MuJoCo e rigenera il video dei checkpoint
python visualize.py --model runs/stage2_*/best_model.zip
python record_demo.py
```

I pesi delle reti non sono versionati (`rusty_training/runs/` è escluso da git):
si ottengono con il comando di training qui sopra, oppure si rigenera il video
con i checkpoint già addestrati in locale.

Il launch apre Gazebo e RViz2 e prepara Rusty alla guida con il rapporto di accettazione
installato. Avvia la teleoperazione in un secondo terminale quando il launch indica che la
sessione è pronta. [Procedura di simulazione e verifica](src/rusty_bringup/README.md)

## Documentazione tecnica

Il progetto documenta interfacce, invarianti e verifiche di ogni componente:

| Documento | Contenuto |
| --- | --- |
| [`rusty_training/README.md`](rusty_training/README.md) | Contratto dell'ambiente, reward, metriche, risultati, playback e registrazione |
| [`rusty_training/envs/README.md`](rusty_training/envs/README.md) | Osservazione, azioni, terminazione, reward nel dettaglio |
| [`rusty_training/train/README.md`](rusty_training/train/README.md) | Training, selezione dei checkpoint, report |
| [`docs/designs/rusty_lqr_controller.md`](docs/designs/rusty_lqr_controller.md) | Design del controller LQR per `ros2_control` |
| [`src/rusty_description/README.md`](src/rusty_description/README.md) | Modello meccanico: link, giunti, masse, mesh |

Sono in inglese: è la lingua del codice e dei commenti nel repository.

## Stato del progetto

- I modelli e i launch per MuJoCo e Gazebo sono disponibili. Le prove LQR sono documentate nel bringup.
- Il profilo di guida LQR richiede i risultati della calibrazione e delle prove di
  accettazione. Usa `phase:=feedback` per la raccolta dati con le coppie inibite.
- Navigazione Nav2: prevista, non ancora integrata.

## Verifica

```bash
colcon list --base-paths src
env -u PYTHONPATH .venv/bin/python -B rusty_training/visualize.py --help
env -u PYTHONPATH .venv/bin/python rusty_training/record_demo.py --help
```

*Versione inglese del documento: [README.en.md](README.en.md).*
