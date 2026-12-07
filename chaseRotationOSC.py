"""
================================================================================
  IA-ROTATION OSC & CHASERS SPATIALISÉS POUR BEHRINGER WING (Noway 2026)
================================================================================

1. PRÉSENTATION GÉNÉRALE & ARCHITECTURE RÉSEAU
--------------------------------------------------------------------------------
- Console pilotée     : Behringer WING (Protocole OSC UDP Port 2223)
- Serveur Python OSC  : Port d'écoute local 3004 (préfixe /%3004/...)
- Passerelle iPad     : Communication bidirectionnelle OSC (Port 3008) avec
                        l'interface tactile iPad (rotationIPAD2).
- Contrôle Matériel   : 4 boutons physiques GPIO (BCM 22, 23, 24, 25) +
                        4 afficheurs 7 segments pilotés par registre à décalage
                        74HC595 (SDATA=17, SCLK=27, RCLK=18).
- Gestion de Projets  : Sauvegarde / Chargement complet au format JSON
                        (enceintes, angles, plan de salle, vitesses, sens,
                        et tous les chasers).

2. LES 3 ROTATIONS CONTINUES & LE PLAN DE SALLE INTERACTIF
--------------------------------------------------------------------------------
- 3 moteurs de rotation indépendants agissant sur les envois Matrices MX1..MX8 :
  * Rotation 1 : Canal fixe 1 (ex: Juno CH 20) - GO / Pause / Stop / Sens +/-
  * Rotation 2 : Canal fixe 2 (ex: Synth DD CH 15) - GO / Pause / Stop / Sens +/-
  * Rotation 3 : Canal sélectionné en direct sur la Wing ($ctl/$stat/selidx)
- Retour à la position d'origine : À chaque Stop, les niveaux d'envoi matrices
  initiaux du canal sont automatiquement restaurés sur la Wing.
- Plan de salle 25m x 30m :
  * Mode Verrouillé : Déplacement libre en direct de la pastille 'S' (selectCH)
    dans la salle lorsque la Rotation 3 est arrêtée.
  * Mode Déverrouillé : Placement à la souris des 2 à 8 enceintes avec calcul
    automatique des angles ou génération d'un cercle (Horaire / Anti-horaire).
  * Bouton "Grand Plan" : Bascule le plan en plein écran.

3. MÉMOIRES DE ROUTING MATRICES (COLONNES 2 & 3)
--------------------------------------------------------------------------------
- Sécurité "Sauv" :
  * Rouge (Sauv lock)   : Enregistrement bloqué, boutons Recall actifs.
  * Vert (Sauv unlock)  : Enregistrement autorisé sur tous les boutons Store.
- Groupes de canaux (Xchannel 1 & 2) : Supportent les canaux 1 à 40 (/ch/...)
  ET les retours AUX 41 à 48 (/aux/1..8).
- Transitions fluides : Interpolation cubique croisée anti-creux acoustique
  avec durée réglable en secondes (Sc) sur SauvALL2, Xchannel 1/2, AUX et
  Mémoires 1 à 4.

4. LES 3 FAMILLES DE CHASERS SPATIALISÉS (2 à 8 PAS)
--------------------------------------------------------------------------------
- Règle d'or d'utilisation :
  1. Déverrouillez "Sauv" (Vert) -> Cliquez sur M1..M8 pour capturer les
     niveaux MX1..MX8 actuels du canal choisi sur la Wing.
  2. Verrouillez "Sauv" (Rouge) -> Cliquez sur M1..M8 pour tester un pas à la
     main, ou cliquez sur GO pour lancer le parcours.
  3. Pendant la lecture, le canal est verrouillé. Au Stop, le canal revient
     automatiquement à sa position initiale.
- Les 3 moteurs disponibles :
  * Chasers 1 & 2 (Bas de fenêtre) : Parcours 8 pas avec temps de fondu global
    (Fade s) et modes (Loop +, Loop -, Aller-Retour, Aléatoire).
  * Chasers Synchro (4 - Popup) : 4 parcours synchronisés avec le déclenchement
    d'un Snapshot Audio USB de la Wing (Library -> Shows -> Snapshots 1..N)
    joué sur AUX 2 (CH 42).
  * Chasers Hybrides Pas-à-Pas (4 - Popup) : 4 parcours avancés où chaque pas
    M1..M8 dispose de son propre temps de maintien Hold (s) et de son propre
    temps de transition Fade (s) vers le pas suivant, avec synchronisation
    audio optionnelle ("1x GO" au démarrage ou "Boucle" à chaque tour).
================================================================================
"""

try:
    from gpiozero import Button as Buttongpio
    import RPi.GPIO as GPIO
    HAS_GPIO = True
except (ImportError, RuntimeError):
    HAS_GPIO = False
import threading
import time
from pythonosc import dispatcher, osc_server, udp_client
import json
import os
import fnmatch
import kivy
from kivy.config import Config
import math

Config.set('graphics', 'width', '1220')
Config.set('graphics', 'height', '800')
Config.set('input', 'mouse', 'mouse,multitouch_on_demand')
from kivy.app import App
from kivy.uix.boxlayout import BoxLayout
from kivy.uix.button import Button
from kivy.uix.textinput import TextInput
from kivy.uix.label import Label
from kivy.clock import Clock
from kivy.uix.popup import Popup
from kivy.storage.jsonstore import JsonStore
from kivy.uix.spinner import Spinner
from kivy.uix.dropdown import DropDown
from kivy.uix.widget import Widget
from kivy.graphics import Color, Line, Ellipse, Rectangle
from kivy.core.text import Label as CoreLabel
from kivy.uix.progressbar import ProgressBar

import socket

# Configuration des broches GPIO
SDATA = 17  # DS
SCLK = 27   # SH_CP
RCLK = 18   # ST_CP

if HAS_GPIO:
    try:
        GPIO.setwarnings(False)
        GPIO.setmode(GPIO.BCM)
        GPIO.setup(SDATA, GPIO.OUT)
        GPIO.setup(SCLK, GPIO.OUT)
        GPIO.setup(RCLK, GPIO.OUT)
    except Exception:
        HAS_GPIO = False

nums = list((0xC0, 0xF9, 0xA4, 0xB0, 0x99, 0x92, 0x82, 0xF8, 0x80, 0x90))
lettres = list((0x88, 0x83, 0xC6, 0xA1, 0x86, 0x8E))

def shift_out(data):
    if not HAS_GPIO:
        return
    GPIO.output(RCLK, GPIO.LOW)
    for i in range(8):
        GPIO.output(SDATA, (data >> (7 - i)) & 1)
        GPIO.output(SCLK, GPIO.HIGH)
        GPIO.output(SCLK, GPIO.LOW)
    GPIO.output(RCLK, GPIO.HIGH)

nb_enceinte = 5
chfixe1 = 20
chfixe2 = 15

# --- CONFIGURATION API ---
MS_IP = "localhost"
MS_PORT = 8080
URI = f"ws://{MS_IP}:{MS_PORT}/ws"

py_IP = "192.168.1.18"
py_PORT = 9000
URIPY = f"ws://{py_IP}:{py_PORT}/ws"

faderout = 0.0
faderin = 0.0
incrementation = 1.0

counter = 2
rotation1 = 0
rotation2 = 0
rotation3 = 0
dirjoy1 = 0.0
dirjoy10 = 0.0
dirjoy100 = 0.0
minfader = 0
maxfader = 0.76

Mfader1 = Mfader2 = Mfader3 = Mfader4 = Mfader5 = Mfader6 = Mfader7 = Mfader8 = 0
Mfader10 = Mfader20 = Mfader30 = Mfader40 = Mfader50 = Mfader60 = Mfader70 = Mfader80 = 0
Mfader100 = Mfader200 = Mfader300 = Mfader400 = Mfader500 = Mfader600 = Mfader700 = Mfader800 = 0

puissance1 = 3
puissance2 = 2
Delay = 0.01
selectedCH = 0
Mem_selectedCH = 0
SAUV = 0


class RotaView(BoxLayout):
    nomduprojet = "projet"
    BACKUP_FILE = "wing_routing_backup.json"
    rotation1 = 0
    rotation2 = 0
    rotation3 = 0
    NUM_CHANNELS = 40
    Xchannel1 = list((25, 26, 27, 40))
    Xchannel2 = list((17, 16, 31, 32))
    AUXchannel = list((1, 2))
    NUM_MATRICES = 8

    # Angles personnalisés et sens de rotation (+1 = horaire, -1 = anti-horaire)
    angles_personnalises = list((0.0, 72.0, 144.0, 216.0, 288.0))
    sens_rot1 = -1
    sens_rot2 = 1
    sens_rot3 = 1
    pause_rot1 = False
    pause_rot2 = False
    pause_rot3 = False

    def action_pause1(self):
        if rotation1 == 1:
            self.pause_rot1 = not self.pause_rot1
            self.bouton_pause1.text = "Reprise" if self.pause_rot1 else "Pause"
            self.bouton_pause1.background_color = "#2ecc71" if self.pause_rot1 else "#f1c40f"

    def action_pause2(self):
        if rotation2 == 1:
            self.pause_rot2 = not self.pause_rot2
            self.bouton_pause2.text = "Reprise" if self.pause_rot2 else "Pause"
            self.bouton_pause2.background_color = "#2ecc71" if self.pause_rot2 else "#f1c40f"

    def action_pause3(self):
        if rotation3 == 1:
            self.pause_rot3 = not self.pause_rot3
            self.bouton_pause3.text = "Reprise" if self.pause_rot3 else "Pause"
            self.bouton_pause3.background_color = "#2ecc71" if self.pause_rot3 else "#f1c40f"

    boutons_store = list((
        "bouton_storememo1xchan1", "bouton_storesauvALL1", "bouton_storesauvALL2",
        "bouton_storeinterpolXch1_1", "bouton_storeinterpolXch1_2",
        "bouton_storeinterpolXch2_1", "bouton_storeinterpolXch2_2",
        "bouton_storeinterpolAUX_1", "bouton_storeinterpolAUX_2",
        "bouton_recallMemoxch1_1", "bouton_storeMemoxch1_1", "bouton_storeMemoxch1_2",
        "bouton_storeMemoxch1_3", "bouton_storeMemoxch1_4", "bouton_storeMemoxch2_1",
        "bouton_storeMemoxch2_2", "bouton_storeMemoxch2_3", "bouton_storeMemoxch2_4",
        "bouton_storememo1xchan2",
    ))
    boutons_recall = list((
        "bouton_recallmemo1xchan1", "bouton_recallsauvALL1", "bouton_recallsauvALL2",
        "bouton_recallinterpolXch1_1", "bouton_recallinterpolXch1_2",
        "bouton_recallinterpolXch2_1", "bouton_recallinterpolXch2_2",
        "bouton_recallinterpolAUX_1", "bouton_recallinterpolAUX_2",
        "bouton_recallMemoxch1_1", "bouton_recallMemoxch1_2",
        "bouton_recallMemoxch1_3", "bouton_recallMemoxch1_4", "bouton_recallMemoxch2_1",
        "bouton_recallMemoxch2_2", "bouton_recallMemoxch2_3", "bouton_recallMemoxch2_4",
        "bouton_recallmemo1xchan2",
    ))

    backup_data = {}
    responses_received = 0
    expected_responses = NUM_CHANNELS * NUM_MATRICES
    Xresponses_received = 0
    Xexpected_responses = len(Xchannel1) * NUM_MATRICES
    AUXresponses_received = 0
    AUXexpected_responses = len(AUXchannel) * NUM_MATRICES
    lock = threading.Lock()
    sync_event = threading.Event()
    boucles_actives = {}
    threads = {}
    def _chemin_projet_json(self, nom_projet):
        dossier_script = os.path.dirname(os.path.abspath(__file__))
        dossier_projets = os.path.join(dossier_script, "Projets")
        os.makedirs(dossier_projets, exist_ok=True)
        chemin_propre = os.path.join(dossier_projets, f"{nom_projet}.json")
        chemin_racine = os.path.join(dossier_script, f"{nom_projet}.json")
        # Si l'ancien fichier est encore à la racine et pas encore dans Projets/, on le lit là-bas
        if not os.path.exists(chemin_propre) and os.path.exists(chemin_racine):
            return chemin_racine
        return chemin_propre

    def _chemin_backup(self, nom_fichier):
        dossier_script = os.path.dirname(os.path.abspath(__file__))
        dossier_projets = os.path.join(dossier_script, "Projets")
        dossier_memoires = os.path.join(dossier_projets, f"Memoires_{self.nomduprojet}")
        os.makedirs(dossier_memoires, exist_ok=True)

        nom_seul = os.path.basename(nom_fichier)
        chemin_trie = os.path.join(dossier_memoires, nom_seul)
        chemin_projets = os.path.join(dossier_projets, nom_seul)
        chemin_racine = os.path.join(dossier_script, nom_seul)

        # Compatibilité : si l'ancienne mémoire est encore dans Projets/ ou à la racine, on la lit là-bas
        if not os.path.exists(chemin_trie):
            if os.path.exists(chemin_projets):
                return chemin_projets
            if os.path.exists(chemin_racine):
                return chemin_racine
        return chemin_trie

    def matrix_send_handler(self, address, *args):
        try:
            parts = address.split('/')
            ch_num = int(parts[2])
            mtx_num = parts[4]
            level_db = args[0]
            with self.lock:
                if f"ch_{ch_num}" not in self.backup_data:
                    self.backup_data[f"ch_{ch_num}"] = {}
                self.backup_data[f"ch_{ch_num}"][f"{mtx_num}"] = level_db
                self.responses_received += 1
                if self.responses_received >= self.expected_responses:
                    self.sync_event.set()
        except (ValueError, IndexError):
            pass

    def Xchannel_matrix_send_handler(self, address, *args):
        try:
            parts = address.split('/')
            ch_num = int(parts[2])
            mtx_num = parts[4]
            level_db = args[0]
            with self.lock:
                if f"ch_{ch_num}" not in self.backup_data:
                    self.backup_data[f"ch_{ch_num}"] = {}
                self.backup_data[f"ch_{ch_num}"][f"{mtx_num}"] = level_db
                self.Xresponses_received += 1
                if self.Xresponses_received >= self.Xexpected_responses:
                    self.sync_event.set()
        except (ValueError, IndexError):
            pass

    def AUXchannel_matrix_send_handler(self, address, *args):
        try:
            parts = address.split('/')
            AUX_num = int(parts[2])
            mtx_num = parts[4]
            level_db = args[0]
            with self.lock:
                if f"AUX_{AUX_num}" not in self.backup_data:
                    self.backup_data[f"AUX_{AUX_num}"] = {}
                self.backup_data[f"AUX_{AUX_num}"][f"{mtx_num}"] = level_db
                self.AUXresponses_received += 1
                if self.AUXresponses_received >= self.AUXexpected_responses:
                    self.sync_event.set()
        except (ValueError, IndexError):
            pass
    def sauvegarder_routing_matrices(self, nom_fichier):
        self.txt_adresse_locale1.text = "Sauvegarde en cours"
        with self.lock:
            self.backup_data = {}
            self.responses_received = 0
            self.Xresponses_received = 0
            self.AUXresponses_received = 0
        self.sync_event.clear()

        for ch in range(1, self.NUM_CHANNELS + 1):
            for mat in range(1, self.NUM_MATRICES + 1):
                client3.send_message(f"/%{PYTHON_PORT}/ch/{ch}/send/MX{mat}/lvl", None)
                time.sleep(0.005)

        completed = self.sync_event.wait(timeout=5.0)
        if not completed:
            self.txt_adresse_locale1.text = f"Reçu {self.responses_received}/{self.expected_responses}"

        chemin_cible = self._chemin_backup(nom_fichier)
        if self.backup_data:
            with open(chemin_cible, "w", encoding="utf-8") as f:
                json.dump(self.backup_data, f, indent=4, ensure_ascii=False)
            self.txt_adresse_locale1.text = f"Projets/{os.path.basename(chemin_cible)} OK"

        else:
            self.txt_adresse_locale1.text = "Aucune donnée"

    def sauvegarder_Xchannel_routing_matrices(self, liste_Xchannel, nom_fichier):
        global SAUV
        ancien_sauv = SAUV
        SAUV = 2
        self.txt_adresse_locale1.text = "Sauvegarde Xchannel..."
        self.Xexpected_responses = len(liste_Xchannel) * self.NUM_MATRICES
        with self.lock:
            self.backup_data = {}
            self.responses_received = 0
            self.Xresponses_received = 0
            self.AUXresponses_received = 0
        self.sync_event.clear()

        for ch in liste_Xchannel:
            prefix = self._prefix_ch(ch)
            for mat in range(1, self.NUM_MATRICES + 1):
                client3.send_message(f"{prefix}/send/MX{mat}/lvl", None)
                time.sleep(0.005)

        completed = self.sync_event.wait(timeout=1.5)
        SAUV = ancien_sauv
        if not completed:
            self.txt_adresse_locale1.text = f"Reçu {self.Xresponses_received}/{self.Xexpected_responses}"

        chemin_cible = self._chemin_backup(nom_fichier)
        if self.backup_data:
            with open(chemin_cible, "w", encoding="utf-8") as f:
                json.dump(self.backup_data, f, indent=4, ensure_ascii=False)
            self.txt_adresse_locale1.text = f"Projets/{os.path.basename(chemin_cible)} OK"

        else:
            self.txt_adresse_locale1.text = "Aucune donnée"

    def sauvegarder_AUXchannel_routing_matrices(self, liste_AUXchannel, nom_fichier):
        self.txt_adresse_locale1.text = "Sauvegarde AUX..."
        self.AUXexpected_responses = len(liste_AUXchannel) * self.NUM_MATRICES
        with self.lock:
            self.backup_data = {}
            self.responses_received = 0
            self.Xresponses_received = 0
            self.AUXresponses_received = 0
        self.sync_event.clear()

        for AUX in liste_AUXchannel:
            for mat in range(1, self.NUM_MATRICES + 1):
                client3.send_message(f"/%{PYTHON_PORT}/aux/{AUX}/send/MX{mat}/lvl", None)
                time.sleep(0.005)

        completed = self.sync_event.wait(timeout=1.5)
        if not completed:
            self.txt_adresse_locale1.text = f"Reçu {self.AUXresponses_received}/{self.AUXexpected_responses}"

        chemin_cible = self._chemin_backup(nom_fichier)
        if self.backup_data:
            with open(chemin_cible, "w", encoding="utf-8") as f:
                json.dump(self.backup_data, f, indent=4, ensure_ascii=False)
            self.txt_adresse_locale1.text = f"Projets/{os.path.basename(chemin_cible)} OK"

        else:
            self.txt_adresse_locale1.text = "Aucune donnée"

    def restaurer_routing_matrices(self, nom_fichier):
        chemin_cible = self._chemin_backup(nom_fichier)
        try:
            with open(chemin_cible, "r", encoding="utf-8") as f:
                data = json.load(f)
        except FileNotFoundError:
            self.txt_adresse_locale1.text = f"{os.path.basename(chemin_cible)} introuvable"
            return


        commandes_envoyees = 0
        for ch_key, matrices in data.items():
            ch_num = int(ch_key.replace("ch_", ""))
            for mat_key, niveau in matrices.items():
                osc_path = f"/%{PYTHON_PORT}/ch/{ch_num}/send/{mat_key}/lvl"
                nom_val = self.extraire_valeur_wing(niveau, 1)
                niveau_db = self.wing_nominal_to_db(nom_val)
                client3.send_message(osc_path, niveau_db)
                commandes_envoyees += 1
                time.sleep(0.005)
        self.txt_adresse_locale1.text = f"{commandes_envoyees} commandes OSC envoyées"

    def restaurer_Xchannel_routing_matrices(self, nom_fichier):
        chemin_cible = self._chemin_backup(nom_fichier)
        try:
            with open(chemin_cible, "r", encoding="utf-8") as f:
                data = json.load(f)
        except FileNotFoundError:
            self.txt_adresse_locale1.text = f"{os.path.basename(chemin_cible)} introuvable"
            return

        commandes_envoyees = 0
        for ch_key, matrices in data.items():
            ch_num = int(ch_key.replace("ch_", ""))
            for mat_key, niveau in matrices.items():
                osc_path = f"{self._prefix_ch(ch_num)}/send/{mat_key}/lvl"
                niveau_db = self.wing_nominal_to_db(self.extraire_valeur_wing(niveau, 1))
                client3.send_message(osc_path, niveau_db)
                commandes_envoyees += 1
                time.sleep(0.005)
        self.txt_adresse_locale1.text = f"{commandes_envoyees} commandes OSC envoyées"

    def restaurer_AUXchannel_routing_matrices(self, nom_fichier):
        chemin_cible = self._chemin_backup(nom_fichier)
        try:
            with open(chemin_cible, "r", encoding="utf-8") as f:
                data = json.load(f)
        except FileNotFoundError:
            self.txt_adresse_locale1.text = f"{os.path.basename(chemin_cible)} introuvable"
            return

        commandes_envoyees = 0
        for AUX_key, matrices in data.items():
            AUX_num = int(AUX_key.replace("AUX_", ""))
            for mat_key, niveau in matrices.items():
                osc_path = f"/%{PYTHON_PORT}/aux/{AUX_num}/send/{mat_key}/lvl"
                niveau_db = self.wing_nominal_to_db(self.extraire_valeur_wing(niveau, 1))
                client3.send_message(osc_path, niveau_db)
                commandes_envoyees += 1
                time.sleep(0.005)
        self.txt_adresse_locale1.text = f"{commandes_envoyees} commandes OSC envoyées"
    def wing_db_to_nominal(self, db: float) -> float:
        if db <= -144.0:
            return 0.0
        elif db < -60.0:
            return ((db + 144.0) / 84.0) * 0.0625
        elif db < -30.0:
            return (db + 70.0) / 160.0
        elif db < -10.0:
            return (db + 50.0) / 80.0
        else:
            return min(1.0, (db + 30.0) / 40.0)

    def extraire_valeur_wing(self, brute, cible_index=1):
        while isinstance(brute, (list, tuple)) and len(brute) == 1:
            brute = next(iter(brute))

        if isinstance(brute, (list, tuple)):
            val = next(iter(brute), 0.0)
            for i, item in enumerate(brute):
                if i == cible_index:
                    val = item
                    break
            if isinstance(val, str) and ("-oo" in val or "inf" in val.lower()):
                return 0.0
            try:
                return float(val)
            except (ValueError, TypeError):
                return 0.0


        if isinstance(brute, str):
            if "-oo" in brute or "inf" in brute.lower():
                return 0.0
        try:
            db_val = float(brute)
            return self.wing_db_to_nominal(db_val)
        except (ValueError, TypeError):
            return 0.0

    def interpolate_transition(self, json_path_start, json_path_end, duration_seconds, steps):
        chemin_start = self._chemin_backup(json_path_start)
        chemin_end = self._chemin_backup(json_path_end)
        try:
            with open(chemin_start, "r", encoding="utf-8") as f:
                state_start = json.load(f)
        except FileNotFoundError:
            self.txt_adresse_locale1.text = f"{os.path.basename(chemin_start)} introuvable"
            return
        try:
            with open(chemin_end, "r", encoding="utf-8") as f:
                state_end = json.load(f)
        except FileNotFoundError:
            self.txt_adresse_locale1.text = f"{os.path.basename(chemin_end)} introuvable"
            return

        delay = duration_seconds / steps
        for step in range(steps + 1):
            t = float(step / steps)
            for ch_key, matrices in state_start.items():
                for mx_num, start_db in matrices.items():
                    if ch_key not in state_end or mx_num not in state_end[ch_key]:
                        continue
                    val_end = self.extraire_valeur_wing(state_end[ch_key][mx_num], 1)
                    val_start = self.extraire_valeur_wing(start_db, 1)

                    curr_start = val_start * (1 - pow(t, 3))
                    curr_end = val_end * (1 - pow((1 - t), 3))
                    if val_end > val_start:
                        val_curr = val_start if curr_end < val_start else curr_end
                    elif val_end < val_start:
                        val_curr = curr_start if curr_start > curr_end else curr_end
                    else:
                        val_curr = val_end

                    curr_db = self.wing_nominal_to_db(val_curr)
                    ch_num = int(ch_key.replace("ch_", ""))
                    address = f"{self._prefix_ch(ch_num)}/send/{mx_num}/lvl"
                    client3.send_message(address, curr_db)
            time.sleep(delay)

    def AUX_interpolate_transition(self, json_path_startaux, json_path_endaux, duration_seconds, steps):
        chemin_start = self._chemin_backup(json_path_startaux)
        chemin_end = self._chemin_backup(json_path_endaux)
        try:
            with open(chemin_start, "r", encoding="utf-8") as ff:
                state_start = json.load(ff)
        except FileNotFoundError:
            self.txt_adresse_locale1.text = f"{os.path.basename(chemin_start)} introuvable"
            return
        try:
            with open(chemin_end, "r", encoding="utf-8") as ff:
                state_end = json.load(ff)
        except FileNotFoundError:
            self.txt_adresse_locale1.text = f"{os.path.basename(chemin_end)} introuvable"
            return

        delay = float(duration_seconds / steps)
        for step in range(steps + 1):
            t = float(step / steps)
            for AUX_key, matrices in state_start.items():
                for mx_num, start_db in matrices.items():
                    if AUX_key not in state_end or mx_num not in state_end[AUX_key]:
                        continue
                    val_end = self.extraire_valeur_wing(state_end[AUX_key][mx_num], 1)
                    val_start = self.extraire_valeur_wing(start_db, 1)

                    curr_start = val_start * (1 - pow(t, 3))
                    curr_end = val_end * (1 - pow((1 - t), 3))
                    if val_end > val_start:
                        val_curr = val_start if curr_end < val_start else curr_end
                    elif val_end < val_start:
                        val_curr = curr_start if curr_start > curr_end else curr_end
                    else:
                        val_curr = val_end

                    curr_db = self.wing_nominal_to_db(val_curr)
                    AUX_num = int(AUX_key.replace("AUX_", ""))
                    address = f"/%{PYTHON_PORT}/aux/{AUX_num}/send/{mx_num}/lvl"
                    client3.send_message(address, curr_db)
            time.sleep(delay)

    # --- MOTEUR DES 2 CHASERS DE PARCOURS MATRICES (8 PAS + RETOUR INITIAL) ---
    chasers_parcours = [
        {
            "on": False, "pause": False, "ch": 1, "pas": 4, "fade": 1.5, "mode": "Loop +",
            "mem_positions": [None] * 8,   # Liste de 8 dicts {"MX1": nom, ..., "MX8": nom}
            "init_pos": None,              # Position initiale avant le GO
            "step_idx": 0, "dir": 1, "t_start": 0.0,
            "pos_depart": None, "pos_arrivee": None
        },
        {
            "on": False, "pause": False, "ch": 2, "pas": 4, "fade": 1.5, "mode": "Loop +",
            "mem_positions": [None] * 8,
            "init_pos": None,
            "step_idx": 0, "dir": 1, "t_start": 0.0,
            "pos_depart": None, "pos_arrivee": None
        }
    ]
    _capture_lock = threading.Lock()
    _capture_cible = None       # Tuple (ch_num, dict_resultats, event)

    def _prefix_ch(self, ch_num):
        return f"/%{PYTHON_PORT}/ch/{ch_num}" if ch_num < 41 else f"/%{PYTHON_PORT}/aux/{ch_num - 40}"

    def _capturer_position_canal_wing(self, ch_num, timeout=0.6):
        """Interroge les 8 matrices MX1..MX8 d'un canal sur la Wing et renvoie un dict nominal {MX1: 0.0..1.0}."""
        evt = threading.Event()
        res = {}
        with self._capture_lock:
            self._capture_cible = (ch_num, res, evt)
        prefix = self._prefix_ch(ch_num)
        for m in range(1, 9):
            client3.send_message(f"{prefix}/send/MX{m}/lvl", None)
            time.sleep(0.004)
        evt.wait(timeout=timeout)
        with self._capture_lock:
            self._capture_cible = None
        for m in range(1, 9):
            res.setdefault(f"MX{m}", 0.0)
        return res

    def _envoyer_position_canal_wing(self, ch_num, pos_dict):
        if not pos_dict:
            return
        prefix = self._prefix_ch(ch_num)
        for m in range(1, 9):
            mx_k = f"MX{m}"
            val_nom = float(pos_dict.get(mx_k, 0.0))
            client3.send_message(f"{prefix}/send/{mx_k}/lvl", self.wing_nominal_to_db(val_nom))

    def _widgets_chaser(self, idx):
        if idx == 0:
            return (self.intxt_chaser1_ch, self.intxt_chaser1_pas, self.intxt_chaser1_fade,
                    self.spin_chaser1_mode, self.btn_chaser1_go, self.btn_chaser1_pause)
        return (self.intxt_chaser2_ch, self.intxt_chaser2_pas, self.intxt_chaser2_fade,
                self.spin_chaser2_mode, self.btn_chaser2_go, self.btn_chaser2_pause)

    def action_chaser_mem(self, c_idx, m_idx):
        cp = self.chasers_parcours[c_idx]
        if cp["on"]:
            self.txt_adresse_locale1.text = f"Chase {c_idx+1} actif : canal verrouillé"
            return
        w_ch, _, _, _, _, _ = self._widgets_chaser(c_idx)
        ch_num = int(w_ch.text.strip()) if w_ch.text.strip().isdigit() else 1
        cp["ch"] = ch_num

        if SAUV == 1:
            # Capture la position actuelle du canal sur la Wing dans M(m_idx+1)
            def _job_capture():
                pos = self._capturer_position_canal_wing(ch_num)
                cp["mem_positions"][m_idx] = pos
                Clock.schedule_once(lambda dt: self.rafraichir_boutons_chasers())
                Clock.schedule_once(lambda dt: setattr(self.txt_adresse_locale1, "text", f"Chase {c_idx+1} M{m_idx+1} capturé (CH {ch_num})"))
            threading.Thread(target=_job_capture, daemon=True).start()
        else:
            # Rappel manuel de la mémoire M(m_idx+1) sur le canal choisi
            pos = cp["mem_positions"][m_idx]
            if pos is None:
                self.txt_adresse_locale1.text = f"Chase {c_idx+1} M{m_idx+1} vide !"
                return
            self._envoyer_position_canal_wing(ch_num, pos)
            self.txt_adresse_locale1.text = f"Chase {c_idx+1} M{m_idx+1} -> CH {ch_num}"

    def action_chaser_go(self, c_idx):
        cp = self.chasers_parcours[c_idx]
        if cp["on"]:
            return
        w_ch, w_pas, w_fade, w_mode, w_go, w_pause = self._widgets_chaser(c_idx)
        ch_num = int(w_ch.text.strip()) if w_ch.text.strip().isdigit() else 1
        nb_pas = max(2, min(8, int(w_pas.text.strip()))) if w_pas.text.strip().isdigit() else 4
        try:
            fade_s = max(0.0, float(w_fade.text.replace(",", ".")))
        except ValueError:
            fade_s = 1.0

        # Vérifie qu'au moins M1 est mémorisé
        if cp["mem_positions"][ 0 ] is None:
            self.txt_adresse_locale1.text = f"Erreur : M1 vide sur Chase {c_idx+1}"
            return
        for i in range(nb_pas):
            if cp["mem_positions"][i] is None:
                cp["mem_positions"][i] = dict(cp["mem_positions"][ 0 ])

        cp["ch"] = ch_num
        cp["pas"] = nb_pas
        cp["fade"] = fade_s
        cp["mode"] = w_mode.text
        w_ch.disabled = True   # Verrouille le canal tant que le chase tourne !
        w_pas.disabled = True

        def _lancer():
            cp["init_pos"] = self._capturer_position_canal_wing(ch_num)
            if cp["mode"] == "Loop -":
                cp["step_idx"] = nb_pas - 1
                cp["dir"] = -1
            else:
                cp["step_idx"] = 0
                cp["dir"] = 1
            cp["pos_depart"] = dict(cp["init_pos"])
            cp["pos_arrivee"] = dict(cp["mem_positions"][cp["step_idx"]])
            cp["t_start"] = time.time()
            cp["pause"] = False
            cp["on"] = True
            Clock.schedule_once(lambda dt: self._maj_etat_go_chaser(c_idx, True))
            Clock.schedule_once(lambda dt: self.demarrer_boucle(1))

        threading.Thread(target=_lancer, daemon=True).start()

    def _maj_etat_go_chaser(self, c_idx, actif):
        w_ch, w_pas, _, _, w_go, w_pause = self._widgets_chaser(c_idx)
        w_ch.disabled = actif
        w_pas.disabled = actif
        w_go.background_color = "#cd5c5c" if actif else "#568203"
        w_pause.text = "Pause"
        w_pause.background_color = "#f1c40f"
        self.rafraichir_boutons_chasers()
        client2.send_message(f"/chase/{c_idx + 1}", 1 if actif else 0)

    def action_chaser_pause(self, c_idx):
        cp = self.chasers_parcours[c_idx]
        if not cp["on"]:
            return
        cp["pause"] = not cp["pause"]
        _, _, _, _, _, w_pause = self._widgets_chaser(c_idx)
        w_pause.text = "Reprise" if cp["pause"] else "Pause"
        w_pause.background_color = "#2ecc71" if cp["pause"] else "#f1c40f"
        if not cp["pause"]:
            cp["t_start"] = time.time()

    def action_chaser_stop(self, c_idx):
        cp = self.chasers_parcours[c_idx]
        if not cp["on"]:
            return
        cp["on"] = False
        cp["pause"] = False
        # Retour immédiat à la position initiale capturée avant le GO
        if cp["init_pos"] is not None:
            self._envoyer_position_canal_wing(cp["ch"], cp["init_pos"])
        self._maj_etat_go_chaser(c_idx, False)
        self.arreter_boucle(1)
        self.txt_adresse_locale1.text = f"Chase {c_idx+1} stoppé -> retour position initiale CH {cp['ch']}"

    def rafraichir_boutons_chasers(self):
        for c_idx in range(2):
            cp = self.chasers_parcours[c_idx]
            for m_idx in range(8):
                btn = self.ids.get(f"btn_ch{c_idx+1}_m{m_idx+1}")
                if not btn:
                    continue
                if cp["on"] and cp["step_idx"] == m_idx:
                    btn.background_color = "#00e5ff"   # Pas en cours (Cyan)
                elif cp["mem_positions"][m_idx] is not None:
                    btn.background_color = "#2CE154"   # Mémoire remplie (Vert)
                else:
                    btn.background_color = (.8, .8, 0, 1)  # Mémoire vide (Jaune par défaut)

    courbe_chasers = "Puissance Constante"  # Choix : "Puissance Constante", "Cubique", "S-Curve"

    def basculer_courbe_chasers(self):
        ordre = ["Puissance Constante", "Cubique", "S-Curve", "Linéaire"]
        idx = (ordre.index(self.courbe_chasers) + 1) % len(ordre) if self.courbe_chasers in ordre else 0
        self.courbe_chasers = ordre[idx]
        self._maj_bouton_courbe_ui()
        self.txt_adresse_locale1.text = f"Courbe Chasers -> {self.courbe_chasers}"

    def _maj_bouton_courbe_ui(self):
        btn = getattr(self, "bouton_courbe_chaser", None)
        if not btn:
            return
        if self.courbe_chasers == "Puissance Constante":
            btn.text = "Courbe: Cos/Sin"
            btn.background_color = "#2980b9"
        elif self.courbe_chasers == "Cubique":
            btn.text = "Courbe: Cubique"
            btn.background_color = "#8e44ad"
        elif self.courbe_chasers == "S-Curve":
            btn.text = "Courbe: S-Curve"
            btn.background_color = "#16a085"
        else:
            btn.text = "Courbe: Linéaire"
            btn.background_color = "#d35400"

    def _calculer_niveau_courbe(self, val_start, val_end, t):
        if self.courbe_chasers == "Puissance Constante":
            angle = t * (math.pi / 2.0)
            p_start = (val_start * math.cos(angle)) ** 2
            p_end = (val_end * math.sin(angle)) ** 2
            return math.sqrt(p_start + p_end)

        elif self.courbe_chasers == "S-Curve":
            s = t * t * (3.0 - 2.0 * t)
            return val_start * (1.0 - s) + val_end * s

        elif self.courbe_chasers == "Linéaire":
            return val_start + (val_end - val_start) * t

        else:
            curr_start = val_start * (1 - pow(t, 3))
            curr_end = val_end * (1 - pow((1 - t), 3))
            if val_end > val_start:
                return val_start if curr_end < val_start else curr_end
            elif val_end < val_start:
                return curr_start if curr_start > curr_end else curr_end
            return val_end


    def executer_chasers_parcours(self):
        import random
        maintenant = time.time()
        for c_idx in range(2):
            cp = self.chasers_parcours[c_idx]
            if not cp["on"] or cp["pause"]:
                continue

            # Permet de modifier le temps de fondu ou le mode en direct pendant la lecture
            _, _, w_fade, w_mode, _, _ = self._widgets_chaser(c_idx)
            try:
                cp["fade"] = max(0.0, float(w_fade.text.replace(",", ".")))
            except ValueError:
                pass
            cp["mode"] = w_mode.text

            duree = cp["fade"]
            ecoule = maintenant - cp["t_start"]

            if duree <= 0.02 or ecoule >= duree:
                # Le pas est atteint : on passe au pas suivant selon le mode choisi
                self._envoyer_position_canal_wing(cp["ch"], cp["pos_arrivee"])
                cp["pos_depart"] = dict(cp["pos_arrivee"])
                nb = cp["pas"]
                mode = cp["mode"]

                if mode == "Loop +":
                    cp["step_idx"] = (cp["step_idx"] + 1) % nb
                elif mode == "Loop -":
                    cp["step_idx"] = (cp["step_idx"] - 1) % nb
                elif mode == "Aller-Retour":
                    cp["step_idx"] += cp["dir"]
                    if cp["step_idx"] >= nb - 1:
                        cp["step_idx"] = nb - 1
                        cp["dir"] = -1
                    elif cp["step_idx"] <= 0:
                        cp["step_idx"] = 0
                        cp["dir"] = 1
                elif mode == "Aléatoire":
                    if nb > 1:
                        candidats = [i for i in range(nb) if i != cp["step_idx"]]
                        cp["step_idx"] = random.choice(candidats)

                cp["pos_arrivee"] = dict(cp["mem_positions"][cp["step_idx"]])
                cp["t_start"] = maintenant
                Clock.schedule_once(lambda dt: self.rafraichir_boutons_chasers())
            else:
                # Votre courbe d'interpolation cubique croisée (identique à interpolate_transition)
                t = max(0.0, min(1.0, ecoule / duree))
                pos_inter = {}
                for m in range(1, 9):
                    mx_k = f"MX{m}"
                    val_start = float(cp["pos_depart"].get(mx_k, 0.0))
                    val_end = float(cp["pos_arrivee"].get(mx_k, 0.0))
                    pos_inter[mx_k] = self._calculer_niveau_courbe(val_start, val_end, t)
                self._envoyer_position_canal_wing(cp["ch"], pos_inter)


    def demarrer_boucle(self, id_boucle):
        if self.boucles_actives.get(id_boucle, False):
            self.txt_adresse_locale1.text = f"La boucle {id_boucle} tourne déjà !"
            return
        self.boucles_actives[id_boucle] = True
        t1 = threading.Thread(target=self.ma_boucle_arriere_plan, args=(id_boucle,))
        t1.daemon = True
        self.threads[id_boucle] = t1
        t1.start()

    def ma_boucle_arriere_plan(self, id_boucle):
        Clock.schedule_once(lambda dt: self.mettre_a_jour_ui(f"Boucle {id_boucle} Démarrée"))
        while self.boucles_actives.get(1, False):
            actif = False
            if rotation1 == 1 and not self.pause_rot1:
                self.Rotary1(Delay)
                actif = True
            if rotation2 == 1 and not self.pause_rot2:
                self.Rotary2(Delay)
                actif = True
            if rotation3 == 1 and not self.pause_rot3:
                self.Rotary3(Delay)
                actif = True
            if any(c["on"] for c in self.chasers_parcours):
                self.executer_chasers_parcours()
                actif = True
            if any(c["on"] for c in self.chasers_synchro):
                self.executer_chasers_synchro()
                actif = True
            if any(c["on"] for c in self.chasers_hybrides):
                self.executer_chasers_hybrides()
                actif = True
            time.sleep(Delay if actif else 0.02)
        Clock.schedule_once(lambda dt: self.mettre_a_jour_ui(f"Boucle {id_boucle} arrêtée."))

    def arreter_boucle(self, id_boucle):
        if (rotation1 == 0 and rotation2 == 0 and rotation3 == 0
                and not any(c["on"] for c in self.chasers_parcours)
                and not any(c["on"] for c in self.chasers_synchro)
                and not any(c["on"] for c in self.chasers_hybrides)):
            if id_boucle in self.boucles_actives:
                self.boucles_actives[id_boucle] = False


    def mettre_a_jour_ui(self, texte):
        self.txt_adresse_locale1.text = texte
        couleur_store = "#E12C48" if SAUV == 0 else ("#2CE154" if SAUV == 1 else None)
        if couleur_store:
            for nom_bouton in self.boutons_store:
                getattr(self, nom_bouton).background_color = couleur_store

        couleur_recall = "#E12C48" if (rotation1 == 1 or rotation2 == 1 or rotation3 == 1) else "#2CE154"
        for nom_bouton in self.boutons_recall:
            getattr(self, nom_bouton).background_color = couleur_recall

        self.txt_vitesse.text = f"vitesse={int(510 - (10000 * Delay)) / 10}"
        self.intxt_Xchannel1.text = ", ".join(str(x) for x in self.Xchannel1)
        self.intxt_Xchannel2.text = ", ".join(str(x) for x in self.Xchannel2)

    def calculer_et_envoyer_rotation(self, angle_actuel, cible_osc_prefix):
        angles = [float(a) % 360 for a in self.angles_personnalises]
        n = len(angles)
        if n < 2:
            return

        # Calcul géométrique infaillible du sens horaire (+1) ou anti-horaire (-1)
        somme_sin = 0.0
        for i in range(n):
            a1 = math.radians(angles[i])
            a2 = math.radians(angles[(i + 1) % n])
            # Produit vectoriel 2D (0° en haut = sin(a), cos(a))
            somme_sin += (math.sin(a1) * math.cos(a2)) - (math.cos(a1) * math.sin(a2))

        sens_cablage = 1 if somme_sin <= 0 else -1


        idx_out = 0
        idx_in = 1
        pos_rel = 0.0
        etendue = 360.0 / n

        # Chercher dans quel secteur entre l'enceinte i et l'enceinte (i+1) se trouve angle_actuel
        for i in range(n):
            j = (i + 1) % n
            a_depart = float(angles[i])
            a_arrivee = float(angles[j])

            if sens_cablage == 1:
                ecart_secteur = (a_arrivee - a_depart) % 360
                dist_source = (float(angle_actuel) - a_depart) % 360
            else:
                ecart_secteur = (a_depart - a_arrivee) % 360
                dist_source = (a_depart - float(angle_actuel)) % 360

            if ecart_secteur == 0:
                ecart_secteur = 360.0

            if dist_source <= ecart_secteur:
                idx_out = i
                idx_in = j
                pos_rel = dist_source
                etendue = ecart_secteur
                break

        self.calcul_valeur_fader(pos_rel, 0.0, etendue)

        for m in range(n):
            mx_num = m + 1
            if m == idx_out:
                val_db = faderout
            elif m == idx_in:
                val_db = faderin
            else:
                val_db = -144.0
            client3.send_message(f"{cible_osc_prefix}/send/MX{mx_num}/lvl", f"{val_db}")


    def Rotary1(self, rotDelay):
        global dirjoy1
        self.calculer_et_envoyer_rotation(dirjoy1, f"/%{PYTHON_PORT}/ch/{chfixe1}")
        dirjoy1 = (dirjoy1 + self.sens_rot1 * incrementation) % 360
        if counter == 0:
            self.MAJ_LCD()
        

    def Rotary2(self, rotDelay):
        global dirjoy10
        self.calculer_et_envoyer_rotation(dirjoy10, f"/%{PYTHON_PORT}/ch/{chfixe2}")
        dirjoy10 = (dirjoy10 + self.sens_rot2 * incrementation) % 360
        if counter == 1:
            self.MAJ_LCD()

    def Rotary3(self, rotDelay):
        global dirjoy100
        prefix = f"/%{PYTHON_PORT}/ch/{Mem_selectedCH}" if Mem_selectedCH < 41 else f"/%{PYTHON_PORT}/aux/{Mem_selectedCH - 40}"
        self.calculer_et_envoyer_rotation(dirjoy100, prefix)
        dirjoy100 = (dirjoy100 + self.sens_rot3 * incrementation) % 360
        self.MAJ_LCD()

    def map_value(self, x, in_min, in_max, out_min, out_max):
        if in_max == in_min:
            return out_min
        return out_min + (x - in_min) * (out_max - out_min) / (in_max - in_min)

    def wing_nominal_to_db(self, X: float) -> float:
        X = max(0.0, min(1.0, X))
        if X >= 0.5:
            return 40.0 * X - 30.0
        elif X >= 0.25:
            return 80.0 * X - 50.0
        elif X >= 0.0625:
            return 160.0 * X - 70.0
        elif X > 0.0:
            return -144.0 + (X / 0.0625) * 84.0
        else:
            return -144.0

    def calcul_valeur_fader(self, position, anglemin, anglemax):
        global faderout, faderin, incrementation
        coef = self.map_value(position, anglemin, anglemax, minfader, maxfader)
        fader_out = maxfader - (pow(coef, puissance1) / pow(maxfader, puissance2))
        coefinv = self.map_value(position, anglemin, anglemax, maxfader, minfader)
        fader_in = maxfader - (pow(coefinv, puissance1) / pow(maxfader, puissance2))
        incrementation = (1 - fader_in) if fader_in <= fader_out else (1 - fader_out)
        faderin = self.wing_nominal_to_db(fader_in)
        faderout = self.wing_nominal_to_db(fader_out)

    def action_sens1(self):
        self.sens_rot1 *= -1
        self.bouton_sens1.text = "Sens +" if self.sens_rot1 == 1 else "Sens -"

    def action_sens2(self):
        self.sens_rot2 *= -1
        self.bouton_sens2.text = "Sens +" if self.sens_rot2 == 1 else "Sens -"

    def action_sens3(self):
        self.sens_rot3 *= -1
        self.bouton_sens3.text = "Sens +" if self.sens_rot3 == 1 else "Sens -"

    def action_angles(self):
        global nb_enceinte
        try:
            saisie = [float(x.strip()) % 360 for x in self.intxt_angles.text.split(",") if x.strip() != ""]
            if 2 <= len(saisie) <= 8:
                self.angles_personnalises = saisie
                nb_enceinte = len(self.angles_personnalises)
                self.intxt_nb_enceinte.text = str(nb_enceinte)
                self.intxt_angles.text = ", ".join(str(a) for a in self.angles_personnalises)
                self.bouton_angles.background_color = "#568203"
                self.bouton_enceinte.background_color = "#568203"
                self.txt_adresse_locale1.text = f"Angles OK ({nb_enceinte} enc.)"
            else:
                self.bouton_angles.background_color = "#E12C48"
                self.txt_adresse_locale1.text = "Erreur : 2 à 8 angles"
        except ValueError:
            self.bouton_angles.background_color = "#E12C48"
            self.txt_adresse_locale1.text = "Format angles invalide"

    positions_enceintes_m = {}  # Sauvegarde les positions (x_m, y_m) de chaque enceinte

    mode_polaire_plan = False
    plan_verrouille = True
    ch_point_s = 1
    pos_selectch_m = [0.0, 6.0]
    pos_selectch_cible = [0.0, 6.0]

    def action_ch_point_s(self):
        w = getattr(self, "intxt_ch_point_s", None)
        if w and w.text.strip().isdigit():
            val = int(w.text.strip())
            if 1 <= val <= 48:
                self.ch_point_s = val
                w.text = str(val)
                if getattr(self, "bouton_ch_point_s", None):
                    self.bouton_ch_point_s.background_color = "#568203"
                self.envoyer_position_libre_selectch()
                return
        if getattr(self, "bouton_ch_point_s", None):
            self.bouton_ch_point_s.background_color = "#E12C48"
        self.lbl_plan_info.text = "Erreur : CH Point S entre 1 et 48"

    def _pas_lissage_selectch(self, dt):
        cx, cy = self.pos_selectch_cible
        mx, my = self.pos_selectch_m
        dx, dy = cx - mx, cy - my
        if abs(dx) < 0.005 and abs(dy) < 0.005:
            return
        nx = round(mx + dx * 0.30, 3)
        ny = round(my + dy * 0.30, 3)
        self.pos_selectch_m = [nx, ny]
        self.envoyer_position_libre_selectch()
        if self.plan_widget:
            self.plan_widget.redessiner()

    def envoyer_position_libre_selectch(self):
        w = getattr(self, "intxt_ch_point_s", None)
        if w and w.text.strip().isdigit():
            val = int(w.text.strip())
            if 1 <= val <= 48:
                self.ch_point_s = val

        ch_num = self.ch_point_s
        prefix = f"/%{PYTHON_PORT}/ch/{ch_num}" if ch_num < 41 else f"/%{PYTHON_PORT}/aux/{ch_num - 40}"
        xm, ym = self.pos_selectch_m
        n = len(self.positions_enceintes_m)
        if n < 2:
            return

        poids = []
        exposant = 2.0
        rayon_min = 0.8

        for idx in sorted(self.positions_enceintes_m.keys()):
            ex, ey = self.positions_enceintes_m[idx]
            d = math.hypot(xm - ex, ym - ey)
            p = 1.0 / (max(rayon_min, d) ** exposant)
            poids.append(p)

        p_max = max(poids) or 1.0
        equilibre = max(0.0, min(1.0, ((sum(poids) / p_max) - 1.0) / max(1.0, n - 1.0)))
        niveau_cible = 0.75 - (0.15 * equilibre)
        niveaux_nom = [min(0.75, (p / p_max) * niveau_cible) for p in poids]

        for m_idx, val_nom in enumerate(niveaux_nom, start=1):
            val_db = self.wing_nominal_to_db(val_nom)
            client3.send_message(f"{prefix}/send/MX{m_idx}/lvl", f"{val_db}")

        ang = round((math.degrees(math.atan2(xm, ym))) % 360, 1)
        dist = round(math.hypot(xm, ym), 1)
        self.lbl_plan_info.text = f"Point S (CH {ch_num}) : X={round(xm, 1)}m Y={round(ym, 1)}m | {ang}° ({dist}m)"

    def basculer_verrou_plan(self):
        self.plan_verrouille = not self.plan_verrouille
        if self.plan_verrouille:
            self.bouton_verrou_plan.text = "Verrouillé"
            self.bouton_verrou_plan.background_color = "#E12C48"
            self.lbl_plan_info.text = "Plan verrouillé (lecture seule)"
        else:
            self.bouton_verrou_plan.text = "Déverrouillé"
            self.bouton_verrou_plan.background_color = "#2CE154"
            self.lbl_plan_info.text = "Déplacez vos enceintes..."

    plan_widget = None

    def init_plan_permanent(self):
        largeur_m = 25.0
        profondeur_m = 30.0

        n = len(self.angles_personnalises)
        if len(self.positions_enceintes_m) != n:
            self.positions_enceintes_m = {}
            for i, ang in enumerate(self.angles_personnalises):
                rad = math.radians(ang)
                self.positions_enceintes_m[i] = [round(8.0 * math.sin(rad), 1), round(8.0 * math.cos(rad), 1)]

        class PlanCanvasPermanent(Widget):
            def __init__(self, pv, **kwargs):
                super().__init__(**kwargs)
                self.pv = pv
                self.enceinte_active = None
                
                self.bind(pos=self.redessiner, size=self.redessiner)
                self.selectch_actif = False

            def salle_vers_ecran(self, xm, ym):
                echelle = min(self.width / largeur_m, self.height / profondeur_m) * 0.99
                return self.center_x + xm * echelle, self.center_y + ym * echelle, echelle

            def ecran_vers_salle(self, px, py):
                echelle = min(self.width / largeur_m, self.height / profondeur_m) * 0.99
                if echelle <= 0:
                    return 0.0, 0.0
                xm = max(-largeur_m / 2.0, min(largeur_m / 2.0, (px - self.center_x) / echelle))
                ym = max(-profondeur_m / 2.0, min(profondeur_m / 2.0, (py - self.center_y) / echelle))
                return round(xm, 2), round(ym, 2)

            def redessiner(self, *args):
                if self.width <= 10 or self.height <= 10:
                    return
                self.canvas.clear()
                x0, y0, ech = self.salle_vers_ecran(-largeur_m / 2.0, -profondeur_m / 2.0)
                w_px, h_px = largeur_m * ech, profondeur_m * ech

                with self.canvas:
                    # Fond salle 25m x 30m
                    Color(0.11, 0.13, 0.17, 1)
                    Rectangle(pos=(x0, y0), size=(w_px, h_px))

                    # Grille métrée 1m / 5m
                    for gx in range(-12, 13):
                        px, _, _ = self.salle_vers_ecran(gx, 0)
                        Color(0.0, 0.7, 0.7, 0.5) if gx == 0 else (Color(0.35, 0.4, 0.5, 0.45) if gx % 5 == 0 else Color(0.22, 0.25, 0.3, 0.3))
                        Line(points=[px, y0, px, y0 + h_px], width=1.1 if gx % 5 == 0 else 0.7)

                    for gy in range(-15, 16):
                        _, py, _ = self.salle_vers_ecran(0, gy)
                        Color(0.0, 0.7, 0.7, 0.5) if gy == 0 else (Color(0.35, 0.4, 0.5, 0.45) if gy % 5 == 0 else Color(0.22, 0.25, 0.3, 0.3))
                        Line(points=[x0, py, x0 + w_px, py], width=1.1 if gy % 5 == 0 else 0.7)

                    # Repère polaire optionnel
                    if self.pv.mode_polaire_plan:
                        Color(0.9, 0.6, 0.1, 0.4)
                        for r_m in (3, 6, 9, 12):
                            Line(circle=(self.center_x, self.center_y, r_m * ech), width=1.0)

                    # Contour et barre de scène (Haut = 0°)
                    Color(0.0, 0.85, 0.9, 1)
                    Line(rectangle=(x0, y0, w_px, h_px), width=1.5)
                    Color(0.9, 0.3, 0.1, 0.85)
                    Rectangle(pos=(self.center_x - 3 * ech, y0 + h_px - 5), size=(6 * ech, 5))

                    # Centre d'écoute
                    Color(0.2, 0.9, 0.4, 1)
                    Ellipse(pos=(self.center_x - 5, self.center_y - 5), size=(10, 10))

                    # Enceintes placées
                    for idx, (xm, ym) in self.pv.positions_enceintes_m.items():
                        ex, ey, _ = self.salle_vers_ecran(xm, ym)
                        Color(1, 0.6, 0.1, 0.35)
                        Line(points=[self.center_x, self.center_y, ex, ey], width=1.0)
                        Color(0.2, 1.0, 0.3, 1) if self.enceinte_active == idx else Color(0.95, 0.35, 0.15, 1)
                        Ellipse(pos=(ex - 11, ey - 11), size=(22, 22))
                        # Numéro de l'enceinte centré dans la pastille
                        lbl_num = CoreLabel(text=str(idx + 1), font_size=14, bold=True)
                        lbl_num.refresh()
                        tex = lbl_num.texture
                        Color(1, 1, 1, 1)
                        Rectangle(pos=(ex - tex.width / 2.0, ey - tex.height / 2.0), size=tex.size, texture=tex)

                    # Visualisation temps réel des sources (toujours visibles pour régler l'angle de départ)
                    sources = (
                        (1, rotation1, dirjoy1, (0.0, 0.95, 1.0, 1.0 if rotation1 == 1 else 0.55)),   # Rot 1 : Cyan
                        (2, rotation2, dirjoy10, (1.0, 0.9, 0.1, 1.0 if rotation2 == 1 else 0.55)),   # Rot 2 : Jaune
                        (3, rotation3, dirjoy100, (1.0, 0.2, 0.8, 1.0 if rotation3 == 1 else 0.55))   # Rot 3 : Magenta
                    )
                    for num_rot, actif, ang_src, col in sources:
                        rad = math.radians(ang_src)
                        sx, sy, _ = self.salle_vers_ecran(8.0 * math.sin(rad), 8.0 * math.cos(rad))
                        Color(*col)
                        Ellipse(pos=(sx - 9, sy - 9), size=(18, 18))
                        lbl_num = CoreLabel(text=str(num_rot), font_size=13, bold=True)
                        lbl_num.refresh()
                        tex = lbl_num.texture
                        Color(0, 0, 0, 1)
                        Rectangle(pos=(sx - tex.width / 2.0, sy - tex.height / 2.0), size=tex.size, texture=tex)

                    # Pastille libre pour SelectCH quand rotation3 est arrêtée
                
                    sxm, sym = self.pv.pos_selectch_m
                    sx, sy, _ = self.salle_vers_ecran(sxm, sym)
                    Color(1.0, 0.2, 0.8, 1)
                    Ellipse(pos=(sx - 11, sy - 11), size=(22, 22))
                    lbl_s = CoreLabel(text="S", font_size=14, bold=True)
                    lbl_s.refresh()
                    tex = lbl_s.texture
                    Color(1, 1, 1, 1)
                    Rectangle(pos=(sx - tex.width / 2.0, sy - tex.height / 2.0), size=tex.size, texture=tex)

            def on_touch_down(self, touch):
                if not self.collide_point(*touch.pos):
                    return False

                # 1. Priorité au réglage/recalage direct des rotations (pastilles 1, 2, 3 — actives ou à l'arrêt)
                sources_actuelles = (
                    (1, dirjoy1),
                    (2, dirjoy10),
                    (3, dirjoy100),
                )
                for num_rot, ang_src in sources_actuelles:
                    rad = math.radians(ang_src)
                    sx, sy, _ = self.salle_vers_ecran(8.0 * math.sin(rad), 8.0 * math.cos(rad))
                    if math.hypot(touch.x - sx, touch.y - sy) <= 20:
                        self.rot_active_drag = num_rot
                        return True

                # 2. Déplacement libre du Point S (toujours actif)
                sxm, sym = self.pv.pos_selectch_m
                sx, sy, _ = self.salle_vers_ecran(sxm, sym)
                if math.hypot(touch.x - sx, touch.y - sy) <= 20:
                    self.selectch_actif = True
                    self.redessiner()
                    return True

                # 3. Déplacement des enceintes (uniquement si le plan est déverrouillé)
                if self.pv.plan_verrouille:
                    self.pv.lbl_plan_info.text = "Plan verrouillé ! (Pastilles S, 1, 2, 3 déplaçables)"
                    return False
                for idx, (xm, ym) in self.pv.positions_enceintes_m.items():
                    ex, ey, _ = self.salle_vers_ecran(xm, ym)
                    if math.hypot(touch.x - ex, touch.y - ey) <= 18:
                        self.enceinte_active = idx
                        self.redessiner()
                        return True
                return False

            def on_touch_move(self, touch):
                global dirjoy1, dirjoy10, dirjoy100

                # 1. Recalage angulaire en direct de la rotation attrapée (1, 2 ou 3)
                num_rot = getattr(self, "rot_active_drag", None)
                if num_rot is not None and self.collide_point(*touch.pos):
                    xm, ym = self.ecran_vers_salle(touch.x, touch.y)
                    nouvel_ang = round((math.degrees(math.atan2(xm, ym))) % 360, 1)
                    if num_rot == 1:
                        dirjoy1 = nouvel_ang
                        if rotation1 == 1 and self.pv.pause_rot1:
                            self.pv.calculer_et_envoyer_rotation(dirjoy1, f"/%{PYTHON_PORT}/ch/{chfixe1}")
                    elif num_rot == 2:
                        dirjoy10 = nouvel_ang
                        if rotation2 == 1 and self.pv.pause_rot2:
                            self.pv.calculer_et_envoyer_rotation(dirjoy10, f"/%{PYTHON_PORT}/ch/{chfixe2}")
                    elif num_rot == 3:
                        dirjoy100 = nouvel_ang
                        if rotation3 == 1 and self.pv.pause_rot3:
                            prefix = f"/%{PYTHON_PORT}/ch/{Mem_selectedCH}" if Mem_selectedCH < 41 else f"/%{PYTHON_PORT}/aux/{Mem_selectedCH - 40}"
                            self.pv.calculer_et_envoyer_rotation(dirjoy100, prefix)
                    self.pv.lbl_plan_info.text = f"Rotation {num_rot} -> {nouvel_ang}°"
                    self.redessiner()
                    return True

                # 2. Déplacement libre du Point S
                if getattr(self, "selectch_actif", False) and self.collide_point(*touch.pos):
                    xm, ym = self.ecran_vers_salle(touch.x, touch.y)
                    self.pv.pos_selectch_cible = [xm, ym]
                    return True

                # 3. Déplacement des enceintes (plan déverrouillé)
                if self.enceinte_active is not None and self.collide_point(*touch.pos):
                    idx = self.enceinte_active
                    xm, ym = self.ecran_vers_salle(touch.x, touch.y)
                    self.pv.positions_enceintes_m[idx] = [xm, ym]
                    ang = round((math.degrees(math.atan2(xm, ym))) % 360, 1)
                    dist = round(math.hypot(xm, ym), 1)
                    self.pv.lbl_plan_info.text = f"Enc {idx + 1}: X={xm}m Y={ym}m | {ang}° ({dist}m)"
                    self.pv.appliquer_angles_depuis_plan()
                    self.redessiner()
                    return True
                return False

            def on_touch_up(self, touch):
                if getattr(self, "rot_active_drag", None) is not None:
                    self.rot_active_drag = None
                    self.redessiner()
                    return True
                if getattr(self, "selectch_actif", False):
                    self.selectch_actif = False
                    self.pv.pos_selectch_m = list(self.pv.pos_selectch_cible)
                    self.pv.envoyer_position_libre_selectch()
                    self.redessiner()
                    return True
                if self.enceinte_active is not None:
                    self.enceinte_active = None
                    self.redessiner()
                    return True
                return False

        self.plan_widget = PlanCanvasPermanent(self)
        self.plan_container.clear_widgets()
        self.plan_container.add_widget(self.plan_widget)

    _mode_grand_plan = False

    def basculer_grand_plan(self):
        self._mode_grand_plan = not self._mode_grand_plan
        # La BoxLayout horizontale principale contient les 4 colonnes (children[3], [2], [1], [0])
        conteneur_colonnes = self.plan_container.parent.parent
        for idx_col in (1, 2, 3):  # Les 3 colonnes de gauche dans Kivy (ordre inversé dans children)
            col = conteneur_colonnes.children[idx_col]
            col.size_hint_x = 0.0001 if self._mode_grand_plan else 1.0
            col.opacity = 0.0 if self._mode_grand_plan else 1.0
            col.disabled = self._mode_grand_plan

        self.ids.bouton_grand_plan.text = "Vue Normale" if self._mode_grand_plan else "Grand Plan"
        self.ids.bouton_grand_plan.background_color = "#27ae60" if self._mode_grand_plan else "#2980b9"
        if self.plan_widget:
            Clock.schedule_once(lambda dt: self.plan_widget.redessiner(), 0.05)


    def appliquer_angles_depuis_plan(self):
        nouveaux_angles = []
        for idx in sorted(self.positions_enceintes_m.keys()):
            xm, ym = self.positions_enceintes_m[idx]
            ang = round((math.degrees(math.atan2(xm, ym))) % 360, 1)
            nouveaux_angles.append(ang)
        self.intxt_angles.text = ", ".join(str(a) for a in nouveaux_angles)
        self.action_angles()

    def basculer_repere_plan(self):
        self.mode_polaire_plan = not self.mode_polaire_plan
        self.bouton_repere_plan.text = "Polaire ON" if self.mode_polaire_plan else "Polaire OFF"
        if self.plan_widget:
            self.plan_widget.redessiner()

    def reset_cercle_plan(self):
        if self.plan_verrouille:
            self.lbl_plan_info.text = "Déverrouillez le plan avant Reset !"
            return
        n = len(self.angles_personnalises)
        self.positions_enceintes_m = {}
        for i in range(n):
            ang = i * (360.0 / n)
            rad = math.radians(ang)
            self.positions_enceintes_m[i] = [round(8.0 * math.sin(rad), 1), round(8.0 * math.cos(rad), 1)]
        self.appliquer_angles_depuis_plan()
        if self.plan_widget:
            self.plan_widget.redessiner()
        self.lbl_plan_info.text = "Cercle parfait (rayon 8m)"

    def rafraichir_plan_temps_reel(self, dt):
        if self.plan_widget and (rotation1 == 1 or rotation2 == 1 or rotation3 == 1):
            self.plan_widget.redessiner()
    def cercle_depuis_enc1(self, sens=1):
        if self.plan_verrouille:
            self.lbl_plan_info.text = "Déverrouillez le plan d'abord !"
            return

        n = len(self.angles_personnalises)
        if n < 2:
            return

        # Récupère la position actuelle de l'Enceinte 1 (index 0)
        x1, y1 = self.positions_enceintes_m.get(0, [0.0, 8.0])
        rayon = max(2.0, math.hypot(x1, y1))
        angle_depart = (math.degrees(math.atan2(x1, y1))) % 360

        self.positions_enceintes_m = {}
        pas = (360.0 / n) * sens

        for i in range(n):
            ang = (angle_depart + i * pas) % 360
            rad = math.radians(ang)
            xm = max(-12.5, min(12.5, round(rayon * math.sin(rad), 1)))
            ym = max(-15.0, min(15.0, round(rayon * math.cos(rad), 1)))
            self.positions_enceintes_m[i] = [xm, ym]

        self.appliquer_angles_depuis_plan()
        if self.plan_widget:
            self.plan_widget.redessiner()

        sens_txt = "Horaire ↻" if sens == 1 else "Anti-horaire ↺"
        self.lbl_plan_info.text = f"Cercle {sens_txt} depuis Enc 1 ({round(angle_depart, 1)}°, R={round(rayon, 1)}m)"


    def action_rota1_go(self):
        global counter
        counter = 0
        self.fct_button3()

    def action_rota1_stop(self):
        global counter
        counter = 0
        self.fct_button4()

    def action_rota2_go(self):
        global counter
        counter = 1
        self.fct_button3()

    def action_rota2_stop(self):
        global counter
        counter = 1
        self.fct_button4()

    def action_rota3_go(self):
        global counter
        counter = 2
        self.fct_button3()

    def action_rota3_stop(self):
        global counter
        counter = 2
        self.fct_button4()

    def action_CHfixe1(self):
        global chfixe1
        if self.intxt_CHfixe1.text.isdigit():
            chfixe1 = int(self.intxt_CHfixe1.text)
            self.chfixe1 = chfixe1

    def action_CHfixe2(self):
        global chfixe2
        if self.intxt_CHfixe2.text.isdigit():
            chfixe2 = int(self.intxt_CHfixe2.text)
            self.chfixe2 = chfixe2

    def action_moinsvite(self):
        global counter
        counter = 3
        self.fct_button3()

    def action_plusvite(self):
        global counter
        counter = 3
        self.fct_button4()

    def action_enceinte(self):
        global nb_enceinte
        NB = self.intxt_nb_enceinte.text.strip()
        if NB.isdigit() and 1 <= int(NB) <= 8:
            nb_enceinte = max(2, min(8, int(NB)))
            self.intxt_nb_enceinte.text = str(nb_enceinte)
            self.angles_personnalises = [round(i * (360.0 / nb_enceinte), 1) for i in range(nb_enceinte)]
            self.intxt_angles.text = ", ".join(str(a) for a in self.angles_personnalises)
            self.cercle_depuis_enc1(1)
            self.bouton_enceinte.background_color = "#568203"
            self.bouton_angles.background_color = "#568203"
            self.bouton_rota1_go.background_color = "#568203"
            self.bouton_rota2_go.background_color = "#568203"
            self.bouton_rota3_go.background_color = "#568203"
            self.txt_adresse_locale1.text = f"nb_enceinte={nb_enceinte}"
        else:
            self.intxt_nb_enceinte.text = "2< nb <8"
            self.bouton_enceinte.background_color = "#E12C48"

    def action_adrresse_Wing(self):
        global WING_IP, client3
        WING_IP = f"{self.intxt_IP_Wing.text}"
        client3 = udp_client.SimpleUDPClient(WING_IP, WING_PORT)
        self.bouton_IP_Wing.background_color = "#568203"

    def demander_confirmation(self, titre, message, action_oui):
        box = BoxLayout(orientation='vertical', padding=10, spacing=10)
        box.add_widget(Label(text=message, halign="center"))
        btn_row = BoxLayout(orientation='horizontal', spacing=10, size_hint_y=None, height=45)
        btn_oui = Button(text="OUI", background_color="#E12C48")
        btn_non = Button(text="NON (Annuler)", background_color="#2ecc71")
        btn_row.add_widget(btn_oui)
        btn_row.add_widget(btn_non)
        box.add_widget(btn_row)

        pop = Popup(
            title=titre,
            content=box,
            size_hint=(None, None),
            size=(380, 200),
            auto_dismiss=False
        )

        def valider(btn):
            pop.dismiss()
            action_oui()

        btn_oui.bind(on_press=valider)
        btn_non.bind(on_press=pop.dismiss)
        pop.open()

    def action_loadprojet(self):
        nom_cible = self.intxt_projet.text.strip()
        if not nom_cible:
            return
        self.demander_confirmation(
            "Confirmation Chargement",
            f"Charger le projet '{nom_cible}' ?\nLes réglages non sauvegardés seront perdus.",
            lambda: self._executer_chargement_projet(nom_cible)
        )

    def _executer_chargement_projet(self, nom_cible):
        global nomduprojet
        self.nomduprojet = nom_cible
        self.intxt_projet.text = nom_cible
        try:
            store = JsonStore(self._chemin_projet_json(self.nomduprojet))
            if not store.exists("Noway"):
                self.txt_adresse_locale1.text = "Aucune sauvegarde trouvée."
                return
            donnees = store.get("Noway")
        except Exception as e:
            self.txt_adresse_locale1.text = f"Fichier JSON corrompu : {self.nomduprojet}"
            return

        liaisons = {
            "nb_enceinte": ("widget", self.intxt_nb_enceinte),
            "WING_IP": ("widget", self.intxt_IP_Wing),
            "chfixe1": ("widget", self.intxt_CHfixe1),
            "chfixe2": ("widget", self.intxt_CHfixe2),
            "selectCH_wing": ("widget", self.intxt_selectCH_wing),
            "Xchannel1": ("list", self.Xchannel1),
            "Xchannel2": ("list", self.Xchannel2),
            "intxt_timesauvALL2": ("widget", self.intxt_timesauvALL2),
            "intxt_timeinterpolXch1_1": ("widget", self.intxt_timeinterpolXch1_1),
            "intxt_timeinterpolXch2_1": ("widget", self.intxt_timeinterpolXch2_1),
            "intxt_timeinterpolAUX_1": ("widget", self.intxt_timeinterpolAUX_1),
            "intxt_timeMemoxch1_1": ("widget", self.intxt_timeMemoxch1_1),
            "intxt_timeMemoxch1_2": ("widget", self.intxt_timeMemoxch1_2),
            "intxt_timeMemoxch1_3": ("widget", self.intxt_timeMemoxch1_3),
            "intxt_timeMemoxch1_4": ("widget", self.intxt_timeMemoxch1_4),
            "intxt_timeMemoxch2_1": ("widget", self.intxt_timeMemoxch2_1),
            "intxt_timeMemoxch2_2": ("widget", self.intxt_timeMemoxch2_2),
            "intxt_timeMemoxch2_3": ("widget", self.intxt_timeMemoxch2_3),
            "intxt_timeMemoxch2_4": ("widget", self.intxt_timeMemoxch2_4),
            "intxt_Memoxch1_1": ("widget", self.intxt_Memoxch1_1),
            "intxt_Memoxch1_2": ("widget", self.intxt_Memoxch1_2),
            "intxt_Memoxch1_3": ("widget", self.intxt_Memoxch1_3),
            "intxt_Memoxch1_4": ("widget", self.intxt_Memoxch1_4),
            "intxt_Memoxch2_1": ("widget", self.intxt_Memoxch2_1),
            "intxt_Memoxch2_2": ("widget", self.intxt_Memoxch2_2),
            "intxt_Memoxch2_3": ("widget", self.intxt_Memoxch2_3),
            "intxt_Memoxch2_4": ("widget", self.intxt_Memoxch2_4),
        }
        for cle, (type_donnee, cible) in liaisons.items():
            if cle in donnees:
                valeur = donnees[cle]
                if type_donnee == "widget":
                    cible.text = str(valeur)
                elif type_donnee == "list":
                    cible.clear()
                    cible.extend(valeur)

        self.action_CHfixe1()
        self.action_CHfixe2()
        self.action_adrresse_Wing()
        self.intxt_Xchannel1.text = ", ".join(str(x) for x in self.Xchannel1)
        self.intxt_Xchannel2.text = ", ".join(str(x) for x in self.Xchannel2)

        if "angles_personnalises" in donnees and len(donnees["angles_personnalises"]) >= 2:
            self.intxt_angles.text = ", ".join(str(a) for a in donnees["angles_personnalises"])
            self.action_angles()
        else:
            self.action_enceinte()

        if "positions_enceintes_m" in donnees and len(donnees["positions_enceintes_m"]) == len(self.angles_personnalises):
            self.positions_enceintes_m = {int(k): v for k, v in donnees["positions_enceintes_m"].items()}
        else:
            n = len(self.angles_personnalises)
            self.positions_enceintes_m = {}
            for i, ang in enumerate(self.angles_personnalises):
                rad = math.radians(ang)
                self.positions_enceintes_m[i] = [round(8.0 * math.sin(rad), 1), round(8.0 * math.cos(rad), 1)]

        if self.plan_widget:
            self.plan_widget.redessiner()

        self.sens_rot1 = int(donnees.get("sens_rot1", -1))
        self.sens_rot2 = int(donnees.get("sens_rot2", 1))
        self.sens_rot3 = int(donnees.get("sens_rot3", 1))
        self.bouton_sens1.text = "Sens +" if self.sens_rot1 == 1 else "Sens -"
        self.bouton_sens2.text = "Sens +" if self.sens_rot2 == 1 else "Sens -"
        self.bouton_sens3.text = "Sens +" if self.sens_rot3 == 1 else "Sens -"
        if "chasers_parcours" in donnees:
            for i in range(min(2, len(donnees["chasers_parcours"]))):
                d_cp = donnees["chasers_parcours"][i]
                w_ch, w_pas, w_fade, w_mode, _, _ = self._widgets_chaser(i)
                w_ch.text = str(d_cp.get("ch", i + 1))
                w_pas.text = str(d_cp.get("pas", 4))
                w_fade.text = str(d_cp.get("fade", "1.5"))
                w_mode.text = d_cp.get("mode", "Loop +")
                self.chasers_parcours[i]["mem_positions"] = d_cp.get("mem_positions", [None] * 8)
            self.rafraichir_boutons_chasers()
        if "chasers_synchro" in donnees:
            for i in range(min(4, len(donnees["chasers_synchro"]))):
                d_cs = donnees["chasers_synchro"][i]
                for cle in ("ch", "son", "pas", "hold", "fade", "mode", "mem_positions"):
                    if cle in d_cs:
                        self.chasers_synchro[i][cle] = d_cs[cle]
            self.rafraichir_ui_synchro()
        if "chasers_hybrides" in donnees:
            for i in range(min(4, len(donnees["chasers_hybrides"]))):
                d_ch = donnees["chasers_hybrides"][i]
                for cle in ("ch", "pas", "use_son", "son", "mode", "mem_positions", "hold_steps", "fade_steps"):
                    if cle in d_ch:
                        self.chasers_hybrides[i][cle] = d_ch[cle]
            self.rafraichir_ui_hybrides()
        if "config_groupes_delays" in donnees:
            for fam in ("bus", "mtx", "main"):
                if fam in donnees["config_groupes_delays"]:
                    self.config_groupes_delays[fam] = donnees["config_groupes_delays"][fam]
        if "pistes_usb_test" in donnees and isinstance(donnees["pistes_usb_test"], list):
            chargees = list(donnees["pistes_usb_test"])
            while len(chargees) < 10:
                chargees.append(len(chargees) + 1)
            self.pistes_usb_test = chargees[:10]
        if "courbe_chasers" in donnees:
            self.courbe_chasers = str(donnees["courbe_chasers"])
            self._maj_bouton_courbe_ui()
        if "ch_point_s" in donnees:
            self.ch_point_s = int(donnees["ch_point_s"])
            if getattr(self, "intxt_ch_point_s", None):
                self.intxt_ch_point_s.text = str(self.ch_point_s)
        if "pos_selectch_m" in donnees and isinstance(donnees["pos_selectch_m"], list):
            self.pos_selectch_m = list(donnees["pos_selectch_m"])
            self.pos_selectch_cible = list(donnees["pos_selectch_m"])

        App.get_running_app().title = f"Rotat°OSC preset={self.nomduprojet}"
        self.txt_adresse_locale1.text = f"{self.nomduprojet} Load"
        

    def ouvrir_menu_projets(self, bouton_appelant):
        dossier_script = os.path.dirname(os.path.abspath(__file__))
        dossier_projets = os.path.join(dossier_script, "Projets")
        os.makedirs(dossier_projets, exist_ok=True)
        projets_set = set()
        for d in (dossier_script, dossier_projets):
            if os.path.isdir(d):
                for fichier in os.listdir(d):
                    if fichier.endswith(".json") and "WING_BACKUP" not in fichier and fichier != "wing_routing_backup.json":
                        projets_set.add(fichier[:-5])
        projets_trouves = sorted(projets_set)


        if not projets_trouves:
            self.txt_adresse_locale1.text = "Aucun projet trouvé"
            return

        dropdown = DropDown(auto_width=False, width=240, max_height=320)
        for nom in projets_trouves:
            btn = Button(
                text=nom,
                size_hint_y=None,
                height=38,
                background_normal='',
                background_color=(0.2, 0.25, 0.35, 1),
                color=(1, 1, 1, 1)
            )
            btn.bind(on_release=lambda b, p=nom: dropdown.select(p))
            dropdown.add_widget(btn)

        def sur_selection(instance, nom_choisi):
            self.intxt_projet.text = nom_choisi
            self.action_loadprojet()

        dropdown.bind(on_select=sur_selection)
        dropdown.open(bouton_appelant)

    def action_saveprojet(self):
        nouveau_nom = self.intxt_projet.text.strip()
        if not nouveau_nom:
            return
        msg = f"Sauvegarder et écraser '{nouveau_nom}' ?" if os.path.exists(self._chemin_projet_json(nouveau_nom)) else f"Créer et sauvegarder le projet '{nouveau_nom}' ?"
        self.demander_confirmation(
            "Confirmation Sauvegarde",
            msg,
            lambda: self._executer_sauvegarde_projet(nouveau_nom)
        )

    def _executer_sauvegarde_projet(self, nom_cible):
        global nomduprojet
        self.nomduprojet = nom_cible
        dossier_projets = os.path.join(os.path.dirname(os.path.abspath(__file__)), "Projets")
        os.makedirs(dossier_projets, exist_ok=True)
        store = JsonStore(os.path.join(dossier_projets, f"{self.nomduprojet}.json"))


        donnees_a_sauvegarder = {
            "nb_enceinte": str(nb_enceinte),
            "angles_personnalises": self.angles_personnalises,
            "positions_enceintes_m": {str(k): v for k, v in self.positions_enceintes_m.items()},
            "sens_rot1": self.sens_rot1,
            "sens_rot2": self.sens_rot2,
            "sens_rot3": self.sens_rot3,
            "WING_IP": str(self.WING_IP),
            "chfixe1": self.intxt_CHfixe1.text,
            "chfixe2": self.intxt_CHfixe2.text,
            "selectCH_wing": self.intxt_selectCH_wing.text,
            "Xchannel1": self.Xchannel1,
            "Xchannel2": self.Xchannel2,
            "intxt_timesauvALL2": self.intxt_timesauvALL2.text,
            "intxt_timeinterpolXch1_1": self.intxt_timeinterpolXch1_1.text,
            "intxt_timeinterpolXch2_1": self.intxt_timeinterpolXch2_1.text,
            "intxt_timeinterpolAUX_1": self.intxt_timeinterpolAUX_1.text,
            "intxt_timeMemoxch1_1": self.intxt_timeMemoxch1_1.text,
            "intxt_timeMemoxch1_2": self.intxt_timeMemoxch1_2.text,
            "intxt_timeMemoxch1_3": self.intxt_timeMemoxch1_3.text,
            "intxt_timeMemoxch1_4": self.intxt_timeMemoxch1_4.text,
            "intxt_timeMemoxch2_1": self.intxt_timeMemoxch2_1.text,
            "intxt_timeMemoxch2_2": self.intxt_timeMemoxch2_2.text,
            "intxt_timeMemoxch2_3": self.intxt_timeMemoxch2_3.text,
            "intxt_timeMemoxch2_4": self.intxt_timeMemoxch2_4.text,
            "intxt_Memoxch1_1": self.intxt_Memoxch1_1.text,
            "intxt_Memoxch1_2": self.intxt_Memoxch1_2.text,
            "intxt_Memoxch1_3": self.intxt_Memoxch1_3.text,
            "intxt_Memoxch1_4": self.intxt_Memoxch1_4.text,
            "intxt_Memoxch2_1": self.intxt_Memoxch2_1.text,
            "intxt_Memoxch2_2": self.intxt_Memoxch2_2.text,
            "intxt_Memoxch2_3": self.intxt_Memoxch2_3.text,
            "intxt_Memoxch2_4": self.intxt_Memoxch2_4.text,
        }
        donnees_a_sauvegarder["chasers_parcours"] = [
            {
                "ch": self.intxt_chaser1_ch.text,
                "pas": self.intxt_chaser1_pas.text,
                "fade": self.intxt_chaser1_fade.text,
                "mode": self.spin_chaser1_mode.text,
                "mem_positions": self.chasers_parcours[ 0 ]["mem_positions"]
            },
            {
                "ch": self.intxt_chaser2_ch.text,
                "pas": self.intxt_chaser2_pas.text,
                "fade": self.intxt_chaser2_fade.text,
                "mode": self.spin_chaser2_mode.text,
                "mem_positions": self.chasers_parcours[ 1 ]["mem_positions"]
          }
        ]
        donnees_a_sauvegarder["chasers_synchro"] = [
            {
                "ch": cs["ch"],
                "son": cs["son"],
                "pas": cs["pas"],
                "hold": cs["hold"],
                "fade": cs["fade"],
                "mode": cs["mode"],
                "mem_positions": cs["mem_positions"]
            }
            for cs in self.chasers_synchro
        ]
        donnees_a_sauvegarder["chasers_hybrides"] = [
           {
                "ch": ch_obj["ch"],
                "pas": ch_obj["pas"],
                "use_son": ch_obj["use_son"],
                "son": ch_obj["son"],
                "mode": ch_obj["mode"],
                "mem_positions": ch_obj["mem_positions"],
                "hold_steps": ch_obj["hold_steps"],
                "fade_steps": ch_obj["fade_steps"]
            }
            for ch_obj in self.chasers_hybrides
        ]
        donnees_a_sauvegarder["config_groupes_delays"] = self.config_groupes_delays
        donnees_a_sauvegarder["pistes_usb_test"] = self.pistes_usb_test
        donnees_a_sauvegarder["courbe_chasers"] = self.courbe_chasers
        donnees_a_sauvegarder["ch_point_s"] = self.ch_point_s
        donnees_a_sauvegarder["pos_selectch_m"] = self.pos_selectch_m
        
        store.put("Noway", **donnees_a_sauvegarder)

        self.action_CHfixe1()
        self.action_CHfixe2()
        self.action_adrresse_Wing()
        self.intxt_Xchannel1.text = ", ".join(str(x) for x in self.Xchannel1)
        self.intxt_Xchannel2.text = ", ".join(str(x) for x in self.Xchannel2)
        App.get_running_app().title = f"Rotat°OSC preset={self.nomduprojet}"
        self.txt_adresse_locale1.text = f"{self.nomduprojet} Saved"
    def action_Xchannel1(self):
        self.Xchannel1 = [int(x.strip()) for x in self.intxt_Xchannel1.text.split(',') if x.strip().isdigit()]
        self.intxt_Xchannel1.text = ", ".join(str(x) for x in self.Xchannel1)

    def action_Xchannel2(self):
        self.Xchannel2 = [int(x.strip()) for x in self.intxt_Xchannel2.text.split(',') if x.strip().isdigit()]
        self.intxt_Xchannel2.text = ", ".join(str(x) for x in self.Xchannel2)

    def action_SAUV(self):
        global SAUV
        if SAUV == 0 and rotation1 == 0 and rotation2 == 0 and rotation3 == 0:
            SAUV = 1
            self.mettre_a_jour_ui("ui mise a jour")
            self.boutonsauv.background_color = "#2CE154"
            self.txt_adresse_locale1.text = f"SAUV= {SAUV}"
        elif SAUV == 1:
            SAUV = 0
            self.mettre_a_jour_ui("ui mise a jour")
            self.boutonsauv.background_color = "#E12C48"
            self.txt_adresse_locale1.text = f"SAUV= {SAUV}"

    def action_recallmemo1xchan1(self):
        if rotation1 == 0 and rotation2 == 0 and rotation3 == 0:
            self.restaurer_Xchannel_routing_matrices(f"{self.nomduprojet}_WING_BACKUP_memo1xchan1")

    def action_storememo1xchan1(self):
        global SAUV
        if SAUV == 0:
            self.txt_adresse_locale1.text = "sauvegarde locked"
        elif SAUV == 1 and rotation1 == 0 and rotation2 == 0 and rotation3 == 0:
            SAUV = 2
            self.sauvegarder_Xchannel_routing_matrices(self.Xchannel1, f"{self.nomduprojet}_WING_BACKUP_memo1xchan1")
            SAUV = 1
    def action_recallmemo1xchan2(self):
        if rotation1 == 0 and rotation2 == 0 and rotation3 == 0:
            self.restaurer_Xchannel_routing_matrices(f"{self.nomduprojet}_WING_BACKUP_memo1xchan2")

    def action_storememo1xchan2(self):
        global SAUV
        if SAUV == 0:
            self.txt_adresse_locale1.text = "sauvegarde locked"
        elif SAUV == 1 and rotation1 == 0 and rotation2 == 0 and rotation3 == 0:
            SAUV = 2
            self.sauvegarder_Xchannel_routing_matrices(self.Xchannel2, f"{self.nomduprojet}_WING_BACKUP_memo1xchan2")
            SAUV = 1

    def action_recallsauvALL1(self):
        if rotation1 == 0 and rotation2 == 0 and rotation3 == 0:
            self.restaurer_routing_matrices(f"{self.nomduprojet}_WING_BACKUP_sauvALL1")

    def action_storesauvALL1(self):
        if SAUV == 1 and rotation1 == 0 and rotation2 == 0 and rotation3 == 0:
            self.sauvegarder_routing_matrices(f"{self.nomduprojet}_WING_BACKUP_sauvALL1")

    def action_recallsauvALL2(self):
        if rotation1 == 0 and rotation2 == 0 and rotation3 == 0:
            global SAUV
            X = SAUV
            SAUV = 1
            self.sauvegarder_routing_matrices(f"{self.nomduprojet}_WING_BACKUP_actuelsauvALL2")
            SAUV = X
            time.sleep(0.5)
            self.interpolate_transition(f"{self.nomduprojet}_WING_BACKUP_actuelsauvALL2", f"{self.nomduprojet}_WING_BACKUP_sauvALL2", duration_seconds=float(self.intxt_timesauvALL2.text), steps=20)

    def action_storesauvALL2(self):
        if SAUV == 1 and rotation1 == 0 and rotation2 == 0 and rotation3 == 0:
            self.sauvegarder_routing_matrices(f"{self.nomduprojet}_WING_BACKUP_sauvALL2")

    def action_recallinterpolXch1_1(self):
        if rotation1 == 0 and rotation2 == 0 and rotation3 == 0:
            self.interpolate_transition(f"{self.nomduprojet}_WING_BACKUP_interpolXch1_2", f"{self.nomduprojet}_WING_BACKUP_interpolXch1_1", duration_seconds=float(self.intxt_timeinterpolXch1_1.text), steps=50)

    def action_storeinterpolXch1_1(self):
        global SAUV
        if SAUV == 1 and rotation1 == 0 and rotation2 == 0 and rotation3 == 0:
            SAUV = 2
            self.sauvegarder_Xchannel_routing_matrices(self.Xchannel1, f"{self.nomduprojet}_WING_BACKUP_interpolXch1_1")
            SAUV = 1

    def action_recallinterpolXch1_2(self):
        if rotation1 == 0 and rotation2 == 0 and rotation3 == 0:
            self.interpolate_transition(f"{self.nomduprojet}_WING_BACKUP_interpolXch1_1", f"{self.nomduprojet}_WING_BACKUP_interpolXch1_2", duration_seconds=float(self.intxt_timeinterpolXch1_1.text), steps=50)

    def action_storeinterpolXch1_2(self):
        global SAUV
        if SAUV == 1 and rotation1 == 0 and rotation2 == 0 and rotation3 == 0:
            SAUV = 2
            self.sauvegarder_Xchannel_routing_matrices(self.Xchannel1, f"{self.nomduprojet}_WING_BACKUP_interpolXch1_2")
            SAUV = 1

    def action_recallinterpolXch2_1(self):
        if rotation1 == 0 and rotation2 == 0 and rotation3 == 0:
            self.interpolate_transition(f"{self.nomduprojet}_WING_BACKUP_interpolXch2_2", f"{self.nomduprojet}_WING_BACKUP_interpolXch2_1", duration_seconds=float(self.intxt_timeinterpolXch2_1.text), steps=50)

    def action_storeinterpolXch2_1(self):
        global SAUV
        if SAUV == 1 and rotation1 == 0 and rotation2 == 0 and rotation3 == 0:
            SAUV = 2
            self.sauvegarder_Xchannel_routing_matrices(self.Xchannel2, f"{self.nomduprojet}_WING_BACKUP_interpolXch2_1")
            SAUV = 1

    def action_recallinterpolXch2_2(self):
        if rotation1 == 0 and rotation2 == 0 and rotation3 == 0:
            self.interpolate_transition(f"{self.nomduprojet}_WING_BACKUP_interpolXch2_1", f"{self.nomduprojet}_WING_BACKUP_interpolXch2_2", duration_seconds=float(self.intxt_timeinterpolXch2_1.text), steps=50)

    def action_storeinterpolXch2_2(self):
        global SAUV
        if SAUV == 1 and rotation1 == 0 and rotation2 == 0 and rotation3 == 0:
            SAUV = 2
            self.sauvegarder_Xchannel_routing_matrices(self.Xchannel2, f"{self.nomduprojet}_WING_BACKUP_interpolXch2_2")
            SAUV = 1

    def action_recallinterpolAUX_1(self):
        if rotation1 == 0 and rotation2 == 0 and rotation3 == 0:
            self.AUX_interpolate_transition(f"{self.nomduprojet}_WING_BACKUP_interpolAUX_2", f"{self.nomduprojet}_WING_BACKUP_interpolAUX_1", float(self.intxt_timeinterpolAUX_1.text), 100)

    def action_storeinterpolAUX_1(self):
        global SAUV
        if SAUV == 1 and rotation1 == 0 and rotation2 == 0 and rotation3 == 0:
            SAUV = 3
            self.sauvegarder_AUXchannel_routing_matrices(self.AUXchannel, f"{self.nomduprojet}_WING_BACKUP_interpolAUX_1")
            SAUV = 1

    def action_recallinterpolAUX_2(self):
        if rotation1 == 0 and rotation2 == 0 and rotation3 == 0:
            self.AUX_interpolate_transition(f"{self.nomduprojet}_WING_BACKUP_interpolAUX_1", f"{self.nomduprojet}_WING_BACKUP_interpolAUX_2", float(self.intxt_timeinterpolAUX_1.text), 100)

    def action_storeinterpolAUX_2(self):
        global SAUV
        if SAUV == 1 and rotation1 == 0 and rotation2 == 0 and rotation3 == 0:
            SAUV = 3
            self.sauvegarder_AUXchannel_routing_matrices(self.AUXchannel, f"{self.nomduprojet}_WING_BACKUP_interpolAUX_2")
            SAUV = 1

    def _recall_mem_xch(self, xch_list, suffix, time_widget):
        if rotation1 == 0 and rotation2 == 0 and rotation3 == 0:
            global SAUV
            X = SAUV
            SAUV = 1
            self.sauvegarder_Xchannel_routing_matrices(xch_list, f"{self.nomduprojet}_WING_BACKUP_actuel{suffix}")
            SAUV = X
            self.interpolate_transition(f"{self.nomduprojet}_WING_BACKUP_actuel{suffix}", f"{self.nomduprojet}_WING_BACKUP_{suffix}", float(time_widget.text), steps=100)

    def action_recallMemoxch1_1(self): self._recall_mem_xch(self.Xchannel1, "Memoxch1_1", self.intxt_timeMemoxch1_1)
    def action_storeMemoxch1_1(self):
        if SAUV == 1 and rotation1 == 0 and rotation2 == 0 and rotation3 == 0: self.sauvegarder_Xchannel_routing_matrices(self.Xchannel1, f"{self.nomduprojet}_WING_BACKUP_Memoxch1_1")
    def action_recallMemoxch1_2(self): self._recall_mem_xch(self.Xchannel1, "Memoxch1_2", self.intxt_timeMemoxch1_2)
    def action_storeMemoxch1_2(self):
        if SAUV == 1 and rotation1 == 0 and rotation2 == 0 and rotation3 == 0: self.sauvegarder_Xchannel_routing_matrices(self.Xchannel1, f"{self.nomduprojet}_WING_BACKUP_Memoxch1_2")
    def action_recallMemoxch1_3(self): self._recall_mem_xch(self.Xchannel1, "Memoxch1_3", self.intxt_timeMemoxch1_3)
    def action_storeMemoxch1_3(self):
        if SAUV == 1 and rotation1 == 0 and rotation2 == 0 and rotation3 == 0: self.sauvegarder_Xchannel_routing_matrices(self.Xchannel1, f"{self.nomduprojet}_WING_BACKUP_Memoxch1_3")
    def action_recallMemoxch1_4(self): self._recall_mem_xch(self.Xchannel1, "Memoxch1_4", self.intxt_timeMemoxch1_4)
    def action_storeMemoxch1_4(self):
        if SAUV == 1 and rotation1 == 0 and rotation2 == 0 and rotation3 == 0: self.sauvegarder_Xchannel_routing_matrices(self.Xchannel1, f"{self.nomduprojet}_WING_BACKUP_Memoxch1_4")

    def action_recallMemoxch2_1(self): self._recall_mem_xch(self.Xchannel2, "Memoxch2_1", self.intxt_timeMemoxch2_1)
    def action_storeMemoxch2_1(self):
        if SAUV == 1 and rotation1 == 0 and rotation2 == 0 and rotation3 == 0: self.sauvegarder_Xchannel_routing_matrices(self.Xchannel2, f"{self.nomduprojet}_WING_BACKUP_Memoxch2_1")
    def action_recallMemoxch2_2(self): self._recall_mem_xch(self.Xchannel2, "Memoxch2_2", self.intxt_timeMemoxch2_2)
    def action_storeMemoxch2_2(self):
        if SAUV == 1 and rotation1 == 0 and rotation2 == 0 and rotation3 == 0: self.sauvegarder_Xchannel_routing_matrices(self.Xchannel2, f"{self.nomduprojet}_WING_BACKUP_Memoxch2_2")
    def action_recallMemoxch2_3(self): self._recall_mem_xch(self.Xchannel2, "Memoxch2_3", self.intxt_timeMemoxch2_3)
    def action_storeMemoxch2_3(self):
        if SAUV == 1 and rotation1 == 0 and rotation2 == 0 and rotation3 == 0: self.sauvegarder_Xchannel_routing_matrices(self.Xchannel2, f"{self.nomduprojet}_WING_BACKUP_Memoxch2_3")
    def action_recallMemoxch2_4(self): self._recall_mem_xch(self.Xchannel2, "Memoxch2_4", self.intxt_timeMemoxch2_4)
    def action_storeMemoxch2_4(self):
        if SAUV == 1 and rotation1 == 0 and rotation2 == 0 and rotation3 == 0: self.sauvegarder_Xchannel_routing_matrices(self.Xchannel2, f"{self.nomduprojet}_WING_BACKUP_Memoxch2_4")
    def action_selectCH(self):
        global selectedCH
        saisie = self.intxt_selectCH_wing.text.strip()
        if saisie.isdigit() and 1 <= int(saisie) <= 48:
            selectedCH = int(saisie)
            self.bouton_selectCH_wing.background_color = "#568203"
            self.txt_adresse_locale1.text = f"Rota 3 -> CH {selectedCH}"
            self.MAJ_LCD()
        else:
            self.bouton_selectCH_wing.background_color = "#E12C48"
            self.txt_adresse_locale1.text = "Erreur : CH Rota 3 entre 1 et 48"

    def __init__(self):
        super(RotaView, self).__init__()
        global client, client2, client3, Ipad_port, MIXING_STATION_IP, PYTHON_PORT, WING_IP, WING_PORT
        MIXING_STATION_IP = "192.168.1.18"
        PORT_MS = 3000
        WING_IP = "192.168.1.14"
        WING_PORT = 2223
        Ipad_ip = "192.168.1.11"
        Ipad_port = 3008
        PYTHON_PORT = 3004

        disp = dispatcher.Dispatcher()
        disp.map("*", self.message_handler)
        server = osc_server.ThreadingOSCUDPServer(("0.0.0.0", PYTHON_PORT), disp)
        threading.Thread(target=server.serve_forever, daemon=True).start()

        client = udp_client.SimpleUDPClient(MIXING_STATION_IP, PORT_MS)
        client2 = udp_client.SimpleUDPClient(Ipad_ip, Ipad_port)
        client3 = udp_client.SimpleUDPClient(WING_IP, WING_PORT)
        self.txt_adresse_locale1.text = f"Python port {PYTHON_PORT}"

        if HAS_GPIO:
            button1 = Buttongpio(22, pull_up=True, bounce_time=0.05)
            button1.when_pressed = lambda n=button1: self.sur_appui_physique1(n)
            button2 = Buttongpio(23, pull_up=True, bounce_time=0.05)
            button2.when_pressed = lambda n=button2: self.sur_appui_physique2(n)
            button3 = Buttongpio(24, pull_up=True, bounce_time=0.05)
            button3.when_pressed = lambda n=button3: self.sur_appui_physique3(n)
            button4 = Buttongpio(25, pull_up=True, bounce_time=0.05)
            button4.when_pressed = lambda n=button4: self.sur_appui_physique4(n)


        self.txt_adresse_locale2.text = f"IP:{self.obtenir_ip_locale()}"
        self.init_plan_permanent()
        Clock.schedule_interval(self.rafraichir_plan_temps_reel, 0.05)
        Clock.schedule_interval(self._pas_lissage_selectch, 0.025)
        Clock.schedule_once(self.ouvrir_popup, 0.5)
        self.MAJ_LCD()
        self.mettre_a_jour_ui("ui mise a jour")

    def sur_appui_physique1(self, nom_bouton):
        Clock.schedule_once(lambda dt: self.fct_button1(), 0)

    def sur_appui_physique2(self, nom_bouton):
        Clock.schedule_once(lambda dt: self.fct_button2(), 0)

    def sur_appui_physique3(self, nom_bouton):
        Clock.schedule_once(lambda dt: self.fct_button3(), 0)

    def sur_appui_physique4(self, nom_bouton):
        Clock.schedule_once(lambda dt: self.fct_button4(), 0)

    def message_handler(self, address, *args):
        global counter, Ipad_ip, client2, selectedCH
        global Mfader1, Mfader2, Mfader3, Mfader4, Mfader5, Mfader6, Mfader7, Mfader8
        global Mfader10, Mfader20, Mfader30, Mfader40, Mfader50, Mfader60, Mfader70, Mfader80
        global Mfader100, Mfader200, Mfader300, Mfader400, Mfader500, Mfader600, Mfader700, Mfader800

        premier_arg = next(iter(args), None)
        if getattr(self, "_ecoute_osc_usb", False) and not address.startswith("/ch/") and not address.startswith("/aux/"):
            print(f"[WING OSC] {address} -> {args}")
            msg_txt = f"Reçu Wing : {address} -> {args}"
            Clock.schedule_once(lambda dt, m=msg_txt: setattr(self._lbl_debug_usb, "text", m) if self._lbl_debug_usb else None)

        if premier_arg == 'rot1-go':
            Clock.schedule_once(lambda dt: self.action_rota1_go())
        elif premier_arg == 'rot1-stop':
            Clock.schedule_once(lambda dt: self.action_rota1_stop())
        elif premier_arg == 'rot2-go':
            Clock.schedule_once(lambda dt: self.action_rota2_go())
        elif premier_arg == 'rot2-stop':
            Clock.schedule_once(lambda dt: self.action_rota2_stop())
        elif premier_arg == 'rot3-go':
            Clock.schedule_once(lambda dt: self.action_rota3_go())
        elif premier_arg == 'rot3-stop':
            Clock.schedule_once(lambda dt: self.action_rota3_stop())
        # --- PILOTAGE DES CHASERS, USB & DELAYS DEPUIS ANDROID / IPAD ---
        if address.startswith("/chase/"):
            try:
                _, _, num_str = address.split("/")
                c_idx = int(num_str) - 1
                if 0 <= c_idx <= 1:
                    if premier_arg in (1, 1.0, "go", "GO"):
                        Clock.schedule_once(lambda dt, i=c_idx: self.action_chaser_go(i))
                    elif premier_arg in (0, 0.0, "stop", "STOP"):
                        Clock.schedule_once(lambda dt, i=c_idx: self.action_chaser_stop(i))
                    elif premier_arg in (2, 2.0, "pause", "PAUSE"):
                        Clock.schedule_once(lambda dt, i=c_idx: self.action_chaser_pause(i))
            except (ValueError, IndexError):
                pass

        elif address.startswith("/sync/"):
            try:
                _, _, num_str = address.split("/")
                s_idx = int(num_str) - 1
                if 0 <= s_idx <= 3:
                    if premier_arg in (1, 1.0, "go", "GO"):
                        Clock.schedule_once(lambda dt, i=s_idx: self.action_synchro_go(i))
                    elif premier_arg in (0, 0.0, "stop", "STOP"):
                        Clock.schedule_once(lambda dt, i=s_idx: self.action_synchro_stop(i, stopper_audio=True))
            except (ValueError, IndexError):
                pass

        elif address.startswith("/hyb/"):
            try:
                _, _, num_str = address.split("/")
                h_idx = int(num_str) - 1
                if 0 <= h_idx <= 3:
                    if premier_arg in (1, 1.0, "go", "GO"):
                        Clock.schedule_once(lambda dt, i=h_idx: self.action_hybride_go(i))
                    elif premier_arg in (0, 0.0, "stop", "STOP"):
                        Clock.schedule_once(lambda dt, i=h_idx: self.action_hybride_stop(i))
                    elif premier_arg in (2, 2.0, "pause", "PAUSE"):
                        Clock.schedule_once(lambda dt, i=h_idx: self.action_hybride_pause(i))
            except (ValueError, IndexError):
                pass

        elif address == "/usb/stop":
            Clock.schedule_once(lambda dt: self.stopper_son_usb_wing())

        elif address.startswith("/delaygrp/"):
            try:
                _, _, fam, num_str = address.split("/")
                g_idx = int(num_str) - 1
                if fam in self.config_groupes_delays and 0 <= g_idx < len(self.config_groupes_delays[fam]):
                    if premier_arg == "toggle":
                        Clock.schedule_once(lambda dt, f=fam, i=g_idx: self.basculer_on_off_groupe_delay(f, i))
                    elif isinstance(premier_arg, (int, float)):
                        delta = float(premier_arg)
                        Clock.schedule_once(lambda dt, f=fam, i=g_idx, d=delta: self.modifier_delay_groupe(f, i, d))
            except (ValueError, IndexError):
                pass


        with self._capture_lock:
            if self._capture_cible is not None and premier_arg is not None:
                c_ch, c_res, c_evt = self._capture_cible
                prefix_attendu = f"/ch/{c_ch}/send/MX" if c_ch < 41 else f"/aux/{c_ch - 40}/send/MX"
                if address.startswith(prefix_attendu) and address.endswith("/lvl"):
                    mx_k = address.split("/")[ 4 ]
                    c_res[mx_k] = self.extraire_valeur_wing(premier_arg, 1)
                    if len(c_res) >= 8:
                        c_evt.set()

        if address == "/vitesse":
            if premier_arg == "plus": counter = 3; self.fct_button4()
            elif premier_arg == "moins": counter = 3; self.fct_button3()

        if address == "/ipadip" and premier_arg is not None:
            Ipad_ip = f"{premier_arg}"
            client2 = udp_client.SimpleUDPClient(Ipad_ip, Ipad_port)
            client2.send_message("/pythonip", MIXING_STATION_IP)
            client2.send_message("/ipadip", Ipad_ip)
            client2.send_message("/rot1", rotation1)
            client2.send_message("/rot2", rotation2)
            client2.send_message("/rot3", rotation3)
            self.txt_adresse_locale1.text = f"IPad:{Ipad_ip}"
            self.txt_adresse_locale1.font_size = 12
            threading.Thread(target=self.lire_tous_delays_wing, daemon=True).start()


        if fnmatch.fnmatchcase(address, "/ch/*/send/MX*/lvl"):
            if SAUV == 0 and premier_arg is not None:
                if address == f"/ch/{chfixe1}/send/MX1/lvl": Mfader1 = premier_arg
                elif address == f"/ch/{chfixe1}/send/MX2/lvl": Mfader2 = premier_arg
                elif address == f"/ch/{chfixe1}/send/MX3/lvl": Mfader3 = premier_arg
                elif address == f"/ch/{chfixe1}/send/MX4/lvl": Mfader4 = premier_arg
                elif address == f"/ch/{chfixe1}/send/MX5/lvl": Mfader5 = premier_arg
                elif address == f"/ch/{chfixe1}/send/MX6/lvl": Mfader6 = premier_arg
                elif address == f"/ch/{chfixe1}/send/MX7/lvl": Mfader7 = premier_arg
                elif address == f"/ch/{chfixe1}/send/MX8/lvl": Mfader8 = premier_arg
                elif address == f"/ch/{chfixe2}/send/MX1/lvl": Mfader10 = premier_arg
                elif address == f"/ch/{chfixe2}/send/MX2/lvl": Mfader20 = premier_arg
                elif address == f"/ch/{chfixe2}/send/MX3/lvl": Mfader30 = premier_arg
                elif address == f"/ch/{chfixe2}/send/MX4/lvl": Mfader40 = premier_arg
                elif address == f"/ch/{chfixe2}/send/MX5/lvl": Mfader50 = premier_arg
                elif address == f"/ch/{chfixe2}/send/MX6/lvl": Mfader60 = premier_arg
                elif address == f"/ch/{chfixe2}/send/MX7/lvl": Mfader70 = premier_arg
                elif address == f"/ch/{chfixe2}/send/MX8/lvl": Mfader80 = premier_arg
                elif address == f"/ch/{Mem_selectedCH}/send/MX1/lvl": Mfader100 = premier_arg
                elif address == f"/ch/{Mem_selectedCH}/send/MX2/lvl": Mfader200 = premier_arg
                elif address == f"/ch/{Mem_selectedCH}/send/MX3/lvl": Mfader300 = premier_arg
                elif address == f"/ch/{Mem_selectedCH}/send/MX4/lvl": Mfader400 = premier_arg
                elif address == f"/ch/{Mem_selectedCH}/send/MX5/lvl": Mfader500 = premier_arg
                elif address == f"/ch/{Mem_selectedCH}/send/MX6/lvl": Mfader600 = premier_arg
                elif address == f"/ch/{Mem_selectedCH}/send/MX7/lvl": Mfader700 = premier_arg
                elif address == f"/ch/{Mem_selectedCH}/send/MX8/lvl": Mfader800 = premier_arg
            elif SAUV == 1:
                self.matrix_send_handler(address, *args)
            elif SAUV == 2:
                self.Xchannel_matrix_send_handler(address, *args)

        if fnmatch.fnmatchcase(address, "/aux/*/send/MX*/lvl"):
            if SAUV == 0 and premier_arg is not None:
                if address == f"/aux/{Mem_selectedCH-40}/send/MX1/lvl": Mfader100 = premier_arg
                elif address == f"/aux/{Mem_selectedCH-40}/send/MX2/lvl": Mfader200 = premier_arg
                elif address == f"/aux/{Mem_selectedCH-40}/send/MX3/lvl": Mfader300 = premier_arg
                elif address == f"/aux/{Mem_selectedCH-40}/send/MX4/lvl": Mfader400 = premier_arg
                elif address == f"/aux/{Mem_selectedCH-40}/send/MX5/lvl": Mfader500 = premier_arg
                elif address == f"/aux/{Mem_selectedCH-40}/send/MX6/lvl": Mfader600 = premier_arg
                elif address == f"/aux/{Mem_selectedCH-40}/send/MX7/lvl": Mfader700 = premier_arg
                elif address == f"/aux/{Mem_selectedCH-40}/send/MX8/lvl": Mfader800 = premier_arg
            elif SAUV == 2:
                # Reconvertit /aux/2/send/MX1/lvl en /ch/42/send/MX1/lvl pour Xchannel_matrix_send_handler
                parts = address.split("/")
                aux_as_ch = 40 + int(parts[ 2 ])
                addr_ch = f"/ch/{aux_as_ch}/send/{parts[ 4 ]}/lvl"
                self.Xchannel_matrix_send_handler(addr_ch, *args)
            elif SAUV == 3:
                self.AUXchannel_matrix_send_handler(address, *args)
        if (address.startswith("/mtx/") or address.startswith("/bus/") or address.startswith("/main/")) and address.endswith("/dly/dly") and premier_arg is not None:
            try:
                val_brute = premier_arg if isinstance(premier_arg, (list, tuple)) else premier_arg
                val_ms = float(val_brute)
                self._cache_delays_wing[address] = round(val_ms, 2)
                Clock.schedule_once(lambda dt: self.rafraichir_ui_delays())
            except (ValueError, TypeError):
                pass
        if (address.startswith("/mtx/") or address.startswith("/bus/") or address.startswith("/main/")) and address.endswith("/dly/on") and premier_arg is not None:
            try:
                val_on = premier_arg[0] if isinstance(premier_arg, (list, tuple)) else premier_arg
                est_actif = int(float(val_on)) == 1
                self._cache_on_delays_wing[address] = est_actif
                Clock.schedule_once(lambda dt: self.rafraichir_ui_delays())
            except (ValueError, TypeError):
                pass

        # --- SUIVI EN DIRECT DU LECTEUR USB WING ---
        if address == "/play/$pos" and premier_arg is not None:
            try:
                val = next(iter(premier_arg)) if isinstance(premier_arg, (list, tuple)) else premier_arg
                self._usb_pos_s = float(val)
                if self._usb_total_s <= 0.0:
                    client3.send_message(f"/%{PYTHON_PORT}/play/$total", None)
                    client3.send_message(f"/%{PYTHON_PORT}/play/$song", None)
                Clock.schedule_once(lambda dt: self._rafraichir_lecteur_usb_ui())
            except (ValueError, TypeError):
                pass
        elif address == "/play/$total" and args:
            try:
                val = next(reversed(args))
                self._usb_total_s = float(val)
                Clock.schedule_once(lambda dt: self._rafraichir_lecteur_usb_ui())
            except (ValueError, TypeError):
                pass


        elif address == "/play/$song" and premier_arg is not None:
            self._usb_song_nom = str(premier_arg)
            Clock.schedule_once(lambda dt: self._rafraichir_lecteur_usb_ui())
        elif address == "/play/$actstate" and premier_arg is not None:
            self._usb_actstate = str(premier_arg).upper()
            Clock.schedule_once(lambda dt: self._rafraichir_lecteur_usb_ui())


    def MAJ_LCD(self):
        global selectedCH
        self.txt_vitesse.text = f"vitesse={int(510 - (10000 * Delay)) / 10}"
        client2.send_message("/vitesse", (int(510 - (10000 * Delay)) / 10))
        if counter == 0:
            val = int(dirjoy1)
            shift_out(0x88 - 0x80)
            shift_out(nums[int((val / 100) % 10)])
            shift_out(nums[int((val / 10) % 10)])
            shift_out(nums[int(val % 10)])
        elif counter == 1:
            val = int(dirjoy10)
            shift_out(0x83 - 0x80)
            shift_out(nums[int((val / 100) % 10)])
            shift_out(nums[int((val / 10) % 10)])
            shift_out(nums[int(val % 10)])
        elif counter == 2:
            if rotation3 == 0:
                saisie = self.intxt_selectCH_wing.text.strip()
                if saisie.isdigit() and 1 <= int(saisie) <= 48:
                    selectedCH = int(saisie)
            val = int(selectedCH)
            shift_out(0xC6 - 0x80)
            shift_out(nums[int((val / 10) % 10)])
            shift_out(nums[int(val % 10)] - 0x80)
            shift_out(nums[rotation3])
        elif counter == 3:
            val = int(Delay * 10000)
            shift_out(0xA1 - 0x80)
            shift_out(nums[int((val / 100) % 10)])
            shift_out(nums[int((val / 10) % 10)] - 0x80)
            shift_out(nums[int(val % 10)])

    def fct_button1(self):
        global counter
        counter = min(3, counter + 1)
        self.MAJ_LCD()
        time.sleep(0.5)

    def fct_button2(self):
        global counter
        counter = max(0, counter - 1)
        self.MAJ_LCD()
        time.sleep(0.5)

    def fct_button3(self):
        global rotation1, rotation2, rotation3, Delay, dirjoy1, dirjoy10, SAUV, Mem_selectedCH
        if counter == 0 and rotation1 == 0:
            for m in range(1, 9):
                client3.send_message(f"/%{PYTHON_PORT}/ch/{chfixe1}/send/MX{m}/lvl", list())
            rotation1 = 1
            SAUV = 0
            self.mettre_a_jour_ui("ui mise a jour")
            self.boutonsauv.background_color = "#E12C48"
            self.demarrer_boucle(1)
            self.bouton_rota1_go.background_color = "#cd5c5c"
            client2.send_message("/rot1", rotation1)
            
        elif counter == 1 and rotation2 == 0:
            for m in range(1, 9):
                client3.send_message(f"/%{PYTHON_PORT}/ch/{chfixe2}/send/MX{m}/lvl", list())
            rotation2 = 1
            SAUV = 0
            self.mettre_a_jour_ui("ui mise a jour")
            self.boutonsauv.background_color = "#E12C48"
            self.demarrer_boucle(1)
            self.bouton_rota2_go.background_color = "#cd5c5c"
            client2.send_message("/rot2", rotation2)
            
        elif counter == 2 and rotation3 == 0 and int(selectedCH) not in (chfixe1, chfixe2):
            self.MAJ_LCD()
            Mem_selectedCH = int(selectedCH)
            prefix = f"/%{PYTHON_PORT}/ch/{Mem_selectedCH}" if Mem_selectedCH < 41 else f"/%{PYTHON_PORT}/aux/{Mem_selectedCH - 40}"
            for m in range(1, 9):
                client3.send_message(f"{prefix}/send/MX{m}/lvl", list())
            rotation3 = 1
            SAUV = 0
            self.mettre_a_jour_ui("ui mise a jour")
            self.boutonsauv.background_color = "#E12C48"
            self.demarrer_boucle(1)
            self.bouton_rota3_go.background_color = "#cd5c5c"
            client2.send_message("/rot3", rotation3)
        elif counter == 3:
            Delay = min(0.05, Delay + 0.0005)
        self.MAJ_LCD()
        time.sleep(0.05)

    def fct_button4(self):
        global rotation1, rotation2, rotation3, Delay, SAUV
        if counter == 0 and rotation1 == 1:
            self.pause_rot1 = False
            self.bouton_pause1.text = "Pause"
            self.bouton_pause1.background_color = "#f1c40f"
            rotation1 = 0
            self.arreter_boucle(1)
            self.bouton_rota1_go.background_color = "#568203"
            client2.send_message("/rot1", rotation1)
            vals = (Mfader1, Mfader2, Mfader3, Mfader4, Mfader5, Mfader6, Mfader7, Mfader8)
            for idx, v in enumerate(vals, start=1):
                client3.send_message(f"/%{PYTHON_PORT}/ch/{chfixe1}/send/MX{idx}/lvl", v)
            SAUV = 0
            self.mettre_a_jour_ui("ui mise a jour")
        elif counter == 1 and rotation2 == 1:
            self.pause_rot2 = False
            self.bouton_pause2.text = "Pause"
            self.bouton_pause2.background_color = "#f1c40f"
            rotation2 = 0
            self.arreter_boucle(1)
            self.bouton_rota2_go.background_color = "#568203"
            client2.send_message("/rot2", rotation2)
            vals = (Mfader10, Mfader20, Mfader30, Mfader40, Mfader50, Mfader60, Mfader70, Mfader80)
            for idx, v in enumerate(vals, start=1):
                client3.send_message(f"/%{PYTHON_PORT}/ch/{chfixe2}/send/MX{idx}/lvl", v)
            SAUV = 0
            self.mettre_a_jour_ui("ui mise a jour")
        elif counter == 2 and rotation3 == 1:
            self.pause_rot3 = False
            self.bouton_pause3.text = "Pause"
            self.bouton_pause3.background_color = "#f1c40f"
            rotation3 = 0
            self.pos_selectch_cible = list(self.pos_selectch_m)
            if self.plan_widget: self.plan_widget.redessiner()
            self.arreter_boucle(1)
            self.bouton_rota3_go.background_color = "#568203"
            client2.send_message("/rot3", rotation3)
            prefix = f"/%{PYTHON_PORT}/ch/{Mem_selectedCH}" if Mem_selectedCH < 41 else f"/%{PYTHON_PORT}/aux/{Mem_selectedCH - 40}"
            vals = (Mfader100, Mfader200, Mfader300, Mfader400, Mfader500, Mfader600, Mfader700, Mfader800)
            for idx, v in enumerate(vals, start=1):
                client3.send_message(f"{prefix}/send/MX{idx}/lvl", v)
            SAUV = 0
            self.mettre_a_jour_ui("ui mise a jour")
        elif counter == 3:
            Delay = max(0.0005, Delay - 0.0005)
        self.MAJ_LCD()
        time.sleep(0.05)

    def obtenir_ip_locale(self):
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            s.connect(("8.8.8.8", 80))
            ip_locale = next(iter(s.getsockname()))
        except Exception:
            ip_locale = "127.0.0.1"
        finally:
            s.close()
        return ip_locale

    def action_valid_popup_load(self):
        self.intxt_projet.text = f"{self.nomduprojet}"
        self._executer_chargement_projet(self.nomduprojet)


    def action_valid_popup_NEW(self):
        self.intxt_IP_Wing.text = f"{self.WING_IP}"
        self.intxt_nb_enceinte.text = f"{self.nb_enceinte}"
        self.intxt_projet.text = f"{self.nomduprojet}"
        time.sleep(0.05)
    
    pistes_usb_test = list((1, 2, 3, 4))
    _ecoute_osc_usb = False
    _lbl_debug_usb = None

    def interroger_usb_wing(self):
        self._ecoute_osc_usb = True
        client3.send_message(f"/%{PYTHON_PORT}/*S", None)
        client3.send_message(f"/%{PYTHON_PORT}/$ctl/lib/$actidx", None)
        client3.send_message(f"/%{PYTHON_PORT}/play/$actstate", None)
        if self._lbl_debug_usb:
            self._lbl_debug_usb.text = "Écoute Show/Snapshots & Play active -> testez un numéro de Snapshot (1, 2, 3, 4) !"

    def lancer_son_usb_wing(self, num_piste):
        self._ecoute_osc_usb = True
        saisie = str(num_piste).strip()
        if not saisie.isdigit():
            self.txt_adresse_locale1.text = "Erreur : indiquez le n° de piste dans la playlist USB (1, 2, 3...)"
            return

        idx = max(1, int(saisie))
        print(f"[ENVOI WING USB] Piste #{idx} -> /play/$actionidx + PLAY")
        client3.send_message(f"/%{PYTHON_PORT}/play/$actionidx", [idx])
        time.sleep(0.1)
        client3.send_message(f"/%{PYTHON_PORT}/play/$action", ["PLAY"])
        self.txt_adresse_locale1.text = f"Piste USB #{idx} lancée -> AUX 2 (CH 42)"

    def stopper_son_usb_wing(self):
        client3.send_message(f"/%{PYTHON_PORT}/play/$action", ["STOP"])
        self.txt_adresse_locale1.text = "Lecture USB Stoppée"


    # --- MOTEUR DES 4 CHASERS SYNCHRO SON (POPUP DÉDIÉE) ---
    chasers_synchro = [
        {
            "on": False, "ch": 42, "son": "U:/son1.wav", "pas": 4,
            "hold": 0.5, "fade": 1.0, "mode": "One-Shot",
            "mem_positions": [None] * 8, "init_pos": None,
            "step_idx": 0, "dir": 1, "phase": "fade", "t_phase": 0.0,
            "pos_depart": None, "pos_arrivee": None
        }
        for _ in range(4)
    ]
    _btns_synchro_ui = {}  # Références aux boutons de la popup si ouverte

    def executer_chasers_synchro(self):
        import random
        maintenant = time.time()
        for idx, cs in enumerate(self.chasers_synchro):
            if not cs["on"]:
                continue

            ecoule = maintenant - cs["t_phase"]

            # Phase 1 : Transition (Fade) vers la mémoire cible
            if cs["phase"] == "fade":
                duree = max(0.0, cs["fade"])
                if duree <= 0.02 or ecoule >= duree:
                    self._envoyer_position_canal_wing(cs["ch"], cs["pos_arrivee"])
                    cs["pos_depart"] = dict(cs["pos_arrivee"])
                    cs["phase"] = "hold"
                    cs["t_phase"] = maintenant
                else:
                    t = max(0.0, min(1.0, ecoule / duree))
                    pos_inter = {}
                    for m in range(1, 9):
                        mx_k = f"MX{m}"
                        v0 = float(cs["pos_depart"].get(mx_k, 0.0))
                        v1 = float(cs["pos_arrivee"].get(mx_k, 0.0))
                        pos_inter[mx_k] = self._calculer_niveau_courbe(v0, v1, t)

                    self._envoyer_position_canal_wing(cs["ch"], pos_inter)

            # Phase 2 : Maintien (Hold) sur la mémoire atteinte avant le pas suivant
            elif cs["phase"] == "hold":
                if ecoule >= max(0.0, cs["hold"]):
                    nb = cs["pas"]
                    mode = cs["mode"]
                    termine = False

                    if mode == "One-Shot":
                        if cs["step_idx"] + 1 < nb:
                            cs["step_idx"] += 1
                        else:
                            termine = True
                    elif mode == "Loop +":
                        cs["step_idx"] = (cs["step_idx"] + 1) % nb
                    elif mode == "Loop -":
                        cs["step_idx"] = (cs["step_idx"] - 1) % nb
                    elif mode == "Aller-Retour":
                        cs["step_idx"] += cs["dir"]
                        if cs["step_idx"] >= nb - 1:
                            cs["step_idx"] = nb - 1
                            cs["dir"] = -1
                        elif cs["step_idx"] <= 0:
                            cs["step_idx"] = 0
                            cs["dir"] = 1
                    elif mode == "Aléatoire":
                        if nb > 1:
                            candidats = [i for i in range(nb) if i != cs["step_idx"]]
                            cs["step_idx"] = random.choice(candidats)

                    if termine:
                        Clock.schedule_once(lambda dt, i=idx: self.action_synchro_stop(i, stopper_audio=False))
                    else:
                        cs["pos_arrivee"] = dict(cs["mem_positions"][cs["step_idx"]])
                        cs["phase"] = "fade"
                        cs["t_phase"] = maintenant
                        Clock.schedule_once(lambda dt: self.rafraichir_ui_synchro())

    def action_synchro_mem(self, c_idx, m_idx):
        cs = self.chasers_synchro[c_idx]
        if cs["on"]:
            return
        ch_num = cs["ch"]
        if SAUV == 1:
            def _cap():
                pos = self._capturer_position_canal_wing(ch_num)
                cs["mem_positions"][m_idx] = pos
                Clock.schedule_once(lambda dt: self.rafraichir_ui_synchro())
                Clock.schedule_once(lambda dt: setattr(self.txt_adresse_locale1, "text", f"Synchro {c_idx+1} M{m_idx+1} capturé (CH {ch_num})"))
            threading.Thread(target=_cap, daemon=True).start()
        else:
            pos = cs["mem_positions"][m_idx]
            if pos is not None:
                self._envoyer_position_canal_wing(ch_num, pos)

    def action_synchro_go(self, c_idx):
        cs = self.chasers_synchro[c_idx]
        if cs["on"]:
            return
        if cs["mem_positions"][ 0 ] is None:
            self.txt_adresse_locale1.text = f"Erreur : M1 vide sur Synchro {c_idx+1}"
            return
        for i in range(cs["pas"]):
            if cs["mem_positions"][i] is None:
                cs["mem_positions"][i] = dict(cs["mem_positions"][ 0 ])

        def _go():
            cs["init_pos"] = self._capturer_position_canal_wing(cs["ch"])
            cs["step_idx"] = (cs["pas"] - 1) if cs["mode"] == "Loop -" else 0
            cs["dir"] = -1 if cs["mode"] == "Loop -" else 1
            cs["pos_depart"] = dict(cs["init_pos"])
            cs["pos_arrivee"] = dict(cs["mem_positions"][cs["step_idx"]])
            cs["phase"] = "fade"
            cs["t_phase"] = time.time()
            cs["on"] = True
            client2.send_message(f"/sync/{c_idx + 1}", 1)
            # Lance le son associé sur la Wing en parfaite synchronisation !
            if cs["son"].strip():
                self.lancer_son_usb_wing(cs["son"])

            Clock.schedule_once(lambda dt: self.rafraichir_ui_synchro())
            Clock.schedule_once(lambda dt: self.demarrer_boucle(1))

        threading.Thread(target=_go, daemon=True).start()

    def action_synchro_stop(self, c_idx, stopper_audio=True):
        cs = self.chasers_synchro[c_idx]
        if not cs["on"]:
            return
        cs["on"] = False
        client2.send_message(f"/sync/{c_idx + 1}", 0)
        if stopper_audio:
            self.stopper_son_usb_wing()
        if cs["init_pos"] is not None:
            self._envoyer_position_canal_wing(cs["ch"], cs["init_pos"])
        self.rafraichir_ui_synchro()
        self.arreter_boucle(1)
    def rafraichir_ui_synchro(self):
        for c_idx in range(4):
            cs = self.chasers_synchro[c_idx]
            ui = self._btns_synchro_ui.get(c_idx)
            if not ui:
                continue
            ui["ch"].disabled = cs["on"]
            ui["pas"].disabled = cs["on"]
            ui["son"].disabled = cs["on"]
            ui["go"].background_color = "#cd5c5c" if cs["on"] else "#568203"
            for m_idx in range(8):
                b = ui["mems"][m_idx]
                if cs["on"] and cs["step_idx"] == m_idx:
                    b.background_color = "#00e5ff"   # Pas actif (Cyan)
                elif cs["mem_positions"][m_idx] is not None:
                    b.background_color = "#2CE154"   # Mémorisé (Vert)
                else:
                    b.background_color = (.8, .8, 0, 1)  # Vide (Jaune)
    # --- MOTEUR DES 4 CHASERS HYBRIDES PAS-À-PAS (HOLD & FADE INDIVIDUELS + SON OPTIONNEL) ---
    chasers_hybrides = [
        {
            "on": False, "pause": False, "ch": 1, "pas": 4,
            "use_son": False, "son": "1",
            "mode": "Loop +",
            "mem_positions": [None] * 8,
            "hold_steps": [0.5] * 8,    # Temps de maintien sur M1..M8 (en secondes)
            "fade_steps": [1.0] * 8,    # Temps de transition APRÈS M1..M8 (en secondes)
            "init_pos": None,
            "step_idx": 0, "dir": 1, "phase": "fade", "t_phase": 0.0,
            "duree_fade_courante": 1.0,
            "pos_depart": None, "pos_arrivee": None
        }
        for _ in range(4)
    ]
    _btns_hybrides_ui = {}

    def _prochain_index_hybride(self, ch_obj):
        import random
        nb = ch_obj["pas"]
        mode = ch_obj["mode"]
        idx = ch_obj["step_idx"]
        termine = False

        if mode == "One-Shot":
            if idx + 1 < nb:
                idx += 1
            else:
                termine = True
        elif mode == "Loop +":
            idx = (idx + 1) % nb
        elif mode == "Loop -":
            idx = (idx - 1) % nb
        elif mode == "Aller-Retour":
            idx += ch_obj["dir"]
            if idx >= nb - 1:
                idx = nb - 1
                ch_obj["dir"] = -1
            elif idx <= 0:
                idx = 0
                ch_obj["dir"] = 1
        elif mode == "Aléatoire":
            if nb > 1:
                candidats = [i for i in range(nb) if i != idx]
                idx = random.choice(candidats)
        return idx, termine

    def executer_chasers_hybrides(self):
        maintenant = time.time()
        for idx, ch_obj in enumerate(self.chasers_hybrides):
            if not ch_obj["on"] or ch_obj["pause"]:
                continue

            ecoule = maintenant - ch_obj["t_phase"]

            # Phase 1 : Transition (Fade) vers la mémoire cible
            if ch_obj["phase"] == "fade":
                duree = max(0.0, ch_obj["duree_fade_courante"])
                if duree <= 0.02 or ecoule >= duree:
                    self._envoyer_position_canal_wing(ch_obj["ch"], ch_obj["pos_arrivee"])
                    ch_obj["pos_depart"] = dict(ch_obj["pos_arrivee"])
                    ch_obj["phase"] = "hold"
                    ch_obj["t_phase"] = maintenant
                    Clock.schedule_once(lambda dt: self.rafraichir_ui_hybrides())
                else:
                    t = max(0.0, min(1.0, ecoule / duree))
                    pos_inter = {}
                    for m in range(1, 9):
                        mx_k = f"MX{m}"
                        v0 = float(ch_obj["pos_depart"].get(mx_k, 0.0))
                        v1 = float(ch_obj["pos_arrivee"].get(mx_k, 0.0))
                        pos_inter[mx_k] = self._calculer_niveau_courbe(v0, v1, t)

                    self._envoyer_position_canal_wing(ch_obj["ch"], pos_inter)

            # Phase 2 : Maintien (Hold) propre à la mémoire atteinte
            elif ch_obj["phase"] == "hold":
                hold_courant = max(0.0, float(ch_obj["hold_steps"][ch_obj["step_idx"]]))
                if ecoule >= hold_courant:
                    fade_sortie = max(0.0, float(ch_obj["fade_steps"][ch_obj["step_idx"]]))
                    prochain_idx, termine = self._prochain_index_hybride(ch_obj)

                    if termine:
                        Clock.schedule_once(lambda dt, i=idx: self.action_hybride_stop(i))
                    else:
                        debut_boucle = (prochain_idx == 0 and ch_obj["mode"] in ("Loop +", "Aller-Retour")) or (prochain_idx == ch_obj["pas"] - 1 and ch_obj["mode"] == "Loop -")
                        if debut_boucle and ch_obj["use_son"] and ch_obj.get("son_loop", False) and str(ch_obj["son"]).strip():
                            self.lancer_son_usb_wing(ch_obj["son"])

                        ch_obj["step_idx"] = prochain_idx
                        ch_obj["duree_fade_courante"] = fade_sortie
                        ch_obj["pos_arrivee"] = dict(ch_obj["mem_positions"][prochain_idx])
                        ch_obj["phase"] = "fade"
                        ch_obj["t_phase"] = maintenant
                        Clock.schedule_once(lambda dt: self.rafraichir_ui_hybrides())


    def action_hybride_mem(self, c_idx, m_idx):
        ch_obj = self.chasers_hybrides[c_idx]
        if ch_obj["on"]:
            return
        ch_num = ch_obj["ch"]
        if SAUV == 1:
            def _cap():
                pos = self._capturer_position_canal_wing(ch_num)
                ch_obj["mem_positions"][m_idx] = pos
                Clock.schedule_once(lambda dt: self.rafraichir_ui_hybrides())
                Clock.schedule_once(lambda dt: setattr(self.txt_adresse_locale1, "text", f"Hybride {c_idx+1} M{m_idx+1} capturé (CH {ch_num})"))
            threading.Thread(target=_cap, daemon=True).start()
        else:
            pos = ch_obj["mem_positions"][m_idx]
            if pos is None:
                self.txt_adresse_locale1.text = f"Hybride {c_idx+1} M{m_idx+1} vide (déverrouillez Sauv pour enregistrer) !"
                return
            self._envoyer_position_canal_wing(ch_num, pos)
            self.txt_adresse_locale1.text = f"Hybride {c_idx+1} M{m_idx+1} envoyé -> CH {ch_num}"

    def action_hybride_go(self, c_idx):
        ch_obj = self.chasers_hybrides[c_idx]
        if ch_obj["on"]:
            return
        if ch_obj["mem_positions"][ 0 ] is None:
            self.txt_adresse_locale1.text = f"Erreur : M1 vide sur Hybride {c_idx+1} (déverrouillez Sauv et cliquez M1)"
            return
        for i in range(ch_obj["pas"]):
            if ch_obj["mem_positions"][i] is None:
                ch_obj["mem_positions"][i] = dict(ch_obj["mem_positions"][ 0 ])

        def _go():
            ch_obj["init_pos"] = self._capturer_position_canal_wing(ch_obj["ch"])
            ch_obj["step_idx"] = (ch_obj["pas"] - 1) if ch_obj["mode"] == "Loop -" else 0
            ch_obj["dir"] = -1 if ch_obj["mode"] == "Loop -" else 1
            ch_obj["pos_depart"] = dict(ch_obj["init_pos"])
            ch_obj["pos_arrivee"] = dict(ch_obj["mem_positions"][ch_obj["step_idx"]])
            ch_obj["duree_fade_courante"] = 0.0
            ch_obj["phase"] = "fade"
            ch_obj["t_phase"] = time.time()
            ch_obj["pause"] = False
            ch_obj["on"] = True
            client2.send_message(f"/hyb/{c_idx + 1}", 1)
            
            if ch_obj["use_son"] and str(ch_obj["son"]).strip():
                self.lancer_son_usb_wing(ch_obj["son"])

            Clock.schedule_once(lambda dt: self.rafraichir_ui_hybrides())
            Clock.schedule_once(lambda dt: self.demarrer_boucle(1))

        threading.Thread(target=_go, daemon=True).start()

    def action_hybride_pause(self, c_idx):
        ch_obj = self.chasers_hybrides[c_idx]
        if not ch_obj["on"]:
            return
        ch_obj["pause"] = not ch_obj["pause"]
        if not ch_obj["pause"]:
            ch_obj["t_phase"] = time.time()
        self.rafraichir_ui_hybrides()

    def action_hybride_stop(self, c_idx):
        ch_obj = self.chasers_hybrides[c_idx]
        if not ch_obj["on"]:
            return
        ch_obj["on"] = False
        client2.send_message(f"/hyb/{c_idx + 1}", 0)
        ch_obj["pause"] = False
        if ch_obj["use_son"]:
            self.stopper_son_usb_wing()
        if ch_obj["init_pos"] is not None:
            self._envoyer_position_canal_wing(ch_obj["ch"], ch_obj["init_pos"])
        self.rafraichir_ui_hybrides()
        self.arreter_boucle(1)
    def rafraichir_ui_hybrides(self):
        for c_idx in range(4):
            ch_obj = self.chasers_hybrides[c_idx]
            ui = self._btns_hybrides_ui.get(c_idx)
            if not ui:
                continue
            ui["ch"].disabled = ch_obj["on"]
            ui["pas"].disabled = ch_obj["on"]
            ui["btn_son"].disabled = ch_obj["on"]
            ui["son"].disabled = ch_obj["on"] or (not ch_obj["use_son"])
            ui["go"].background_color = "#cd5c5c" if ch_obj["on"] else "#568203"
            ui["pause"].text = "Reprise" if ch_obj["pause"] else "Pause"
            ui["pause"].background_color = "#2ecc71" if ch_obj["pause"] else "#f1c40f"

            for m_idx in range(8):
                b = ui["mems"][m_idx]
                if ch_obj["on"] and ch_obj["step_idx"] == m_idx:
                    b.background_color = "#00e5ff" if ch_obj["phase"] == "hold" else "#f39c12"
                elif ch_obj["mem_positions"][m_idx] is not None:
                    b.background_color = "#2CE154"
                else:
                    b.background_color = (.8, .8, 0, 1)

    def ouvrir_popup_chasers_hybrides(self):
        box = BoxLayout(orientation='vertical', padding=8, spacing=6)

        top_bar = BoxLayout(orientation='horizontal', spacing=8, size_hint_y=None, height=38)
        lbl_info = Label(
            text="Hold (maintien) et Fade (transition vers pas suivant) individuels. '1x GO' joue le son 1 fois ; 'Boucle' le relance à chaque tour.",
            font_size=12,
            halign="left",
            valign="middle",
            text_size=(760, None),
            size_hint_x=0.70
        )
        btn_sauv_pop = Button(
            text="Sauv UNLOCKED" if SAUV == 1 else "Sauv LOCKED",
            background_normal='',
            background_color="#2CE154" if SAUV == 1 else "#E12C48",
            bold=True,
            size_hint_x=0.16
        )

        def basculer_sauv_pop(b):
            self.action_SAUV()
            b.text = "Sauv UNLOCKED" if SAUV == 1 else "Sauv LOCKED"
            b.background_color = "#2CE154" if SAUV == 1 else "#E12C48"

        btn_sauv_pop.bind(on_press=basculer_sauv_pop)
        btn_stop_usb = Button(text="STOP USB", background_normal='', background_color="#c0392b", bold=True, size_hint_x=0.14)
        btn_stop_usb.bind(on_press=lambda b: self.stopper_son_usb_wing())

        top_bar.add_widget(lbl_info)
        top_bar.add_widget(btn_sauv_pop)
        top_bar.add_widget(btn_stop_usb)
        box.add_widget(top_bar)

        self._btns_hybrides_ui = {}

        for c_idx in range(4):
            ch_obj = self.chasers_hybrides[c_idx]
            ch_obj.setdefault("son_loop", False)

            carte = BoxLayout(orientation='vertical', padding=5, spacing=3, size_hint_y=None, height=138)
            with carte.canvas.before:
                Color(0.14, 0.17, 0.24, 1)
                rect = Rectangle(pos=carte.pos, size=carte.size)
            carte.bind(pos=lambda inst, val, r=rect: setattr(r, 'pos', val),
                       size=lambda inst, val, r=rect: setattr(r, 'size', val))

            l_top = BoxLayout(orientation='horizontal', spacing=4, size_hint_y=None, height=34)

            ti_ch = TextInput(text=str(ch_obj["ch"]), multiline=False, write_tab=False, size_hint_x=0.06)
            ti_pas = TextInput(text=str(ch_obj["pas"]), multiline=False, write_tab=False, size_hint_x=0.05)
            sp_mode = Spinner(
                text=ch_obj["mode"],
                values=("Loop +", "Loop -", "Aller-Retour", "Aléatoire", "One-Shot"),
                size_hint_x=0.13
            )
            btn_use_son = Button(
                text="Son ON" if ch_obj["use_son"] else "Son OFF",
                background_normal='',
                background_color="#2ecc71" if ch_obj["use_son"] else "#7f8c8d",
                bold=True,
                size_hint_x=0.09
            )
            ti_son = TextInput(
                text=str(ch_obj["son"]),
                multiline=False,
                write_tab=False,
                disabled=not ch_obj["use_son"],
                size_hint_x=0.06
            )
            btn_son_loop = Button(
                text="Boucle" if ch_obj["son_loop"] else "1x GO",
                background_normal='',
                background_color="#e67e22" if ch_obj["son_loop"] else "#34495e",
                bold=True,
                disabled=not ch_obj["use_son"],
                size_hint_x=0.08
            )

            b_go = Button(text=f"GO {c_idx+1}", background_normal='', background_color="#568203", bold=True, size_hint_x=0.10)
            b_pause = Button(text="Pause", background_normal='', background_color="#f1c40f", color=(0, 0, 0, 1), bold=True, size_hint_x=0.10)
            b_stop = Button(text=f"STOP {c_idx+1}", background_normal='', background_color="#0065EF", bold=True, size_hint_x=0.10)

            ti_holds = []
            ti_fades = []

            def _maj_hybride(inst=None, val=None, i=c_idx, w_ch=ti_ch, w_pas=ti_pas, w_mode=sp_mode, w_son=ti_son, list_h=ti_holds, list_f=ti_fades):
                d = self.chasers_hybrides[i]
                if w_ch.text.strip().isdigit():
                    d["ch"] = int(w_ch.text.strip())
                if w_pas.text.strip().isdigit():
                    d["pas"] = max(2, min(8, int(w_pas.text.strip())))
                d["mode"] = w_mode.text
                d["son"] = w_son.text.strip()
                for m_i in range(min(8, len(list_h))):
                    try:
                        d["hold_steps"][m_i] = max(0.0, float(list_h[m_i].text.replace(",", ".")))
                    except ValueError:
                        pass
                    try:
                        d["fade_steps"][m_i] = max(0.0, float(list_f[m_i].text.replace(",", ".")))
                    except ValueError:
                        pass

            def _toggle_son(b, i=c_idx, w_son=ti_son, b_loop=btn_son_loop):
                d = self.chasers_hybrides[i]
                d["use_son"] = not d["use_son"]
                b.text = "Son ON" if d["use_son"] else "Son OFF"
                b.background_color = "#2ecc71" if d["use_son"] else "#7f8c8d"
                w_son.disabled = not d["use_son"]
                b_loop.disabled = not d["use_son"]

            def _toggle_son_loop(b, i=c_idx):
                d = self.chasers_hybrides[i]
                d["son_loop"] = not d.get("son_loop", False)
                b.text = "Boucle" if d["son_loop"] else "1x GO"
                b.background_color = "#e67e22" if d["son_loop"] else "#34495e"

            btn_use_son.bind(on_press=_toggle_son)
            btn_son_loop.bind(on_press=_toggle_son_loop)
            for w in (ti_ch, ti_pas, ti_son):
                w.bind(text=_maj_hybride)
            sp_mode.bind(text=_maj_hybride)

            b_go.bind(on_press=lambda b, ci=c_idx, fn=_maj_hybride: (fn(), self.action_hybride_go(ci)))
            b_pause.bind(on_press=lambda b, ci=c_idx: self.action_hybride_pause(ci))
            b_stop.bind(on_press=lambda b, ci=c_idx: self.action_hybride_stop(ci))

            l_top.add_widget(Label(text=f"Hyb {c_idx+1} CH:", bold=True, size_hint_x=0.09))
            l_top.add_widget(ti_ch)
            l_top.add_widget(Label(text="Pas:", size_hint_x=0.04))
            l_top.add_widget(ti_pas)
            l_top.add_widget(sp_mode)
            l_top.add_widget(btn_use_son)
            l_top.add_widget(Label(text="Snap:", size_hint_x=0.05))
            l_top.add_widget(ti_son)
            l_top.add_widget(btn_son_loop)
            l_top.add_widget(b_go)
            l_top.add_widget(b_pause)
            l_top.add_widget(b_stop)

            l_mems = BoxLayout(orientation='horizontal', spacing=4, size_hint_y=None, height=30)
            l_mems.add_widget(Label(text="Mémoires :", font_size=12, size_hint_x=0.10))
            m_btns = []
            for m_idx in range(8):
                bm = Button(text=f"M{m_idx+1}", background_normal='', color=(0, 0, 0, 1), bold=True, size_hint_x=0.1125)
                bm.bind(on_press=lambda b, ci=c_idx, mi=m_idx, fn=_maj_hybride: (fn(), self.action_hybride_mem(ci, mi)))
                m_btns.append(bm)
                l_mems.add_widget(bm)

            l_holds = BoxLayout(orientation='horizontal', spacing=4, size_hint_y=None, height=28)
            l_holds.add_widget(Label(text="Hold (s) :", font_size=12, color=(0.3, 0.9, 1.0, 1), size_hint_x=0.10))
            for m_idx in range(8):
                th = TextInput(text=str(ch_obj["hold_steps"][m_idx]), font_size=12, padding=[4, 4], multiline=False, write_tab=False, size_hint_x=0.1125)
                th.bind(text=_maj_hybride)
                ti_holds.append(th)
                l_holds.add_widget(th)

            l_fades = BoxLayout(orientation='horizontal', spacing=4, size_hint_y=None, height=28)
            l_fades.add_widget(Label(text="Fade (s) :", font_size=12, color=(1.0, 0.7, 0.2, 1), size_hint_x=0.10))
            for m_idx in range(8):
                tf = TextInput(text=str(ch_obj["fade_steps"][m_idx]), font_size=12, padding=[4, 4], multiline=False, write_tab=False, size_hint_x=0.1125)
                tf.bind(text=_maj_hybride)
                ti_fades.append(tf)
                l_fades.add_widget(tf)

            carte.add_widget(l_top)
            carte.add_widget(l_mems)
            carte.add_widget(l_holds)
            carte.add_widget(l_fades)
            box.add_widget(carte)

            self._btns_hybrides_ui[c_idx] = {
                "ch": ti_ch, "pas": ti_pas, "btn_son": btn_use_son, "son": ti_son,
                "mems": m_btns, "go": b_go, "pause": b_pause
            }

        btn_fermer = Button(text="Fermer la fenêtre (les Chasers actifs continuent de tourner)", size_hint_y=None, height=36, background_normal='', background_color="#34495e")
        box.add_widget(btn_fermer)

        pop = Popup(
            title="",
            content=box,
            size_hint=(None, None),
            size=(1180, 680),
            auto_dismiss=False
        )

        def fermer_pop(instance):
            self._btns_hybrides_ui = {}
            pop.dismiss()

        btn_fermer.bind(on_press=fermer_pop)
        self.rafraichir_ui_hybrides()
        pop.open()


    def ouvrir_popup_chasers_synchro(self):
        box = BoxLayout(orientation='vertical', padding=10, spacing=8)

        # Bandeau haut : bouton Sauv (verrou/déverrouillage capture) + Stop USB global
        top_bar = BoxLayout(orientation='horizontal', spacing=10, size_hint_y=None, height=48)
        lbl_info = Label(
            text="1. Déverrouillez 'Sauv' -> cliquez M1..M8 pour capturer le canal.\n2. Verrouillez 'Sauv' -> cliquez GO pour lancer son + parcours.",
            font_size=12,
            halign="left",
            valign="middle",
            text_size=(680, None),
            size_hint_x=0.65
        )
        btn_sauv_pop = Button(
            text="Sauv UNLOCKED" if SAUV == 1 else "Sauv LOCKED",
            background_normal='',
            background_color="#2CE154" if SAUV == 1 else "#E12C48",
            bold=True,
            size_hint_x=0.2
        )

        def basculer_sauv_pop(b):
            self.action_SAUV()
            b.text = "Sauv UNLOCKED" if SAUV == 1 else "Sauv LOCKED"
            b.background_color = "#2CE154" if SAUV == 1 else "#E12C48"

        btn_sauv_pop.bind(on_press=basculer_sauv_pop)
        btn_stop_all_usb = Button(text="STOP USB", background_normal='', background_color="#c0392b", bold=True, size_hint_x=0.15)
        btn_stop_all_usb.bind(on_press=lambda b: self.stopper_son_usb_wing())

        top_bar.add_widget(lbl_info)
        top_bar.add_widget(btn_sauv_pop)
        top_bar.add_widget(btn_stop_all_usb)
        box.add_widget(top_bar)

        self._btns_synchro_ui = {}

        for c_idx in range(4):
            cs = self.chasers_synchro[c_idx]
            carte = BoxLayout(orientation='vertical', padding=6, spacing=4, size_hint_y=None, height=96)
            with carte.canvas.before:
                Color(0.14, 0.17, 0.24, 1)
                rect = Rectangle(pos=carte.pos, size=carte.size)
            carte.bind(pos=lambda inst, val, r=rect: setattr(r, 'pos', val),
                       size=lambda inst, val, r=rect: setattr(r, 'size', val))

            # Ligne A : Nom, Canal CH, Fichier Son USB, Pas, Fade, Hold, Mode
            l_cfg = BoxLayout(orientation='horizontal', spacing=4, size_hint_y=None, height=38)
            l_cfg.add_widget(Label(text=f"Sync {c_idx+1} CH:", bold=True, size_hint_x=0.11))
            ti_ch = TextInput(text=str(cs["ch"]), multiline=False, write_tab=False, size_hint_x=0.07)

            l_cfg.add_widget(Label(text="Son:", size_hint_x=0.05))
            ti_son = TextInput(text=str(cs["son"]), multiline=False, write_tab=False, use_bubble=True, size_hint_x=0.28)

            l_cfg.add_widget(Label(text="Pas:", size_hint_x=0.05))
            ti_pas = TextInput(text=str(cs["pas"]), multiline=False, write_tab=False, size_hint_x=0.05)

            l_cfg.add_widget(Label(text="Fade:", size_hint_x=0.06))
            ti_fade = TextInput(text=str(cs["fade"]), multiline=False, write_tab=False, size_hint_x=0.06)

            l_cfg.add_widget(Label(text="Hold:", size_hint_x=0.06))
            ti_hold = TextInput(text=str(cs["hold"]), multiline=False, write_tab=False, size_hint_x=0.06)

            sp_mode = Spinner(
                text=cs["mode"],
                values=("One-Shot", "Loop +", "Loop -", "Aller-Retour", "Aléatoire"),
                size_hint_x=0.15
            )

            # Synchronisation immédiate des saisies vers cs
            def _maj_params(inst=None, val=None, i=c_idx, w_ch=ti_ch, w_son=ti_son, w_pas=ti_pas, w_fade=ti_fade, w_hold=ti_hold, w_mode=sp_mode):
                d = self.chasers_synchro[i]
                if w_ch.text.strip().isdigit():
                    d["ch"] = int(w_ch.text.strip())
                d["son"] = w_son.text.strip()
                if w_pas.text.strip().isdigit():
                    d["pas"] = max(2, min(8, int(w_pas.text.strip())))
                try:
                    d["fade"] = max(0.0, float(w_fade.text.replace(",", ".")))
                except ValueError:
                    pass
                try:
                    d["hold"] = max(0.0, float(w_hold.text.replace(",", ".")))
                except ValueError:
                    pass
                d["mode"] = w_mode.text

            for w in (ti_ch, ti_son, ti_pas, ti_fade, ti_hold):
                w.bind(text=_maj_params)
            sp_mode.bind(text=_maj_params)

            l_cfg.add_widget(ti_ch)
            l_cfg.add_widget(ti_son)
            l_cfg.add_widget(ti_pas)
            l_cfg.add_widget(ti_fade)
            l_cfg.add_widget(ti_hold)
            l_cfg.add_widget(sp_mode)

            # Ligne B : M1..M8 + GO + STOP
            l_btns = BoxLayout(orientation='horizontal', spacing=4, size_hint_y=None, height=38)
            m_btns = []
            for m_idx in range(8):
                bm = Button(text=f"M{m_idx+1}", background_normal='', color=(0, 0, 0, 1), bold=True, size_hint_x=0.09)
                bm.bind(on_press=lambda b, ci=c_idx, mi=m_idx, fn=_maj_params: (fn(), self.action_synchro_mem(ci, mi)))
                m_btns.append(bm)
                l_btns.add_widget(bm)

            b_go = Button(text=f"GO {c_idx+1}", background_normal='', background_color="#568203", bold=True, size_hint_x=0.14)
            b_stop = Button(text=f"STOP {c_idx+1}", background_normal='', background_color="#0065EF", bold=True, size_hint_x=0.14)

            b_go.bind(on_press=lambda b, ci=c_idx, fn=_maj_params: (fn(), self.action_synchro_go(ci)))
            b_stop.bind(on_press=lambda b, ci=c_idx: self.action_synchro_stop(ci, stopper_audio=True))

            l_btns.add_widget(b_go)
            l_btns.add_widget(b_stop)

            carte.add_widget(l_cfg)
            carte.add_widget(l_btns)
            box.add_widget(carte)

            self._btns_synchro_ui[c_idx] = {
                "ch": ti_ch, "son": ti_son, "pas": ti_pas,
                "mems": m_btns, "go": b_go, "stop": b_stop
            }

        btn_fermer = Button(text="Fermer la fenêtre (les Chasers actifs continuent de tourner)", size_hint_y=None, height=40, background_normal='', background_color="#34495e")
        box.add_widget(btn_fermer)

        pop = Popup(
            title="4 Chasers Spatialisés Synchronisés avec Audio USB Wing",
            content=box,
            size_hint=(None, None),
            size=(1120, 580),
            auto_dismiss=False
        )

        def fermer_pop(instance):
            self._btns_synchro_ui = {}
            pop.dismiss()

        btn_fermer.bind(on_press=fermer_pop)
        self.rafraichir_ui_synchro()
        pop.open()

    # --- GESTIONNAIRE COMPLET DES DELAYS WING (BUS 1-10, MTX 1-8, MAIN 1-4 + GROUPES) ---
    _cache_delays_wing = {}
    _cache_on_delays_wing = {}
    _ui_delays_refs = {"indiv": {}, "grp_lbls": {}, "grp_inputs": {}}

    config_groupes_delays = {
        "bus": [[1, 3], [2, 4, 6], [5]],          # 3 groupes de Bus (1..10)
        "mtx": [[1, 2], [3, 4], [5, 6], [7, 8]],  # 4 groupes de Matrices (1..8)
        "main": [[1, 2], [3, 4]]                  # 2 groupes de Mains (1..4)
    }

    def lire_tous_delays_wing(self):
        cibles = ([f"/bus/{i}" for i in range(1, 11)] +
                  [f"/mtx/{i}" for i in range(1, 9)] +
                  [f"/main/{i}" for i in range(1, 5)])
        for c in cibles:
            client3.send_message(f"/%{PYTHON_PORT}{c}/dly/dly", None)
            client3.send_message(f"/%{PYTHON_PORT}{c}/dly/on", None)
            time.sleep(0.004)

    def _appliquer_delay_unitaire(self, prefix_osc, valeur_ms):
        val = round(max(0.0, min(500.0, float(valeur_ms))), 2)
        client3.send_message(f"/%{PYTHON_PORT}{prefix_osc}/dly/on", 1)
        client3.send_message(f"/%{PYTHON_PORT}{prefix_osc}/dly/dly", val)
        self._cache_delays_wing[f"{prefix_osc}/dly/dly"] = val
        return val

    def modifier_delay_individuel(self, prefix_osc, delta_ms):
        actuel = float(self._cache_delays_wing.get(f"{prefix_osc}/dly/dly", 0.0))
        nouveau = self._appliquer_delay_unitaire(prefix_osc, actuel + delta_ms)
        self.rafraichir_ui_delays()
        self.txt_adresse_locale1.text = f"{prefix_osc} -> Delay = {nouveau:.2f} ms"

    def maj_definition_groupe_delay(self, famille, grp_idx, texte_saisi):
        max_num = 10 if famille == "bus" else (8 if famille == "mtx" else 4)
        nouveaux = []
        for morceau in texte_saisi.replace(";", ",").split(","):
            m = morceau.strip()
            if m.isdigit():
                n = int(m)
                if 1 <= n <= max_num and n not in nouveaux:
                    nouveaux.append(n)

        # Anti-doublon : retire ces numéros des autres groupes de la même famille !
        groupes = self.config_groupes_delays[famille]
        for autre_idx in range(len(groupes)):
            if autre_idx != grp_idx:
                groupes[autre_idx] = [x for x in groupes[autre_idx] if x not in nouveaux]

        groupes[grp_idx] = nouveaux
        self.rafraichir_ui_delays()

    def modifier_delay_groupe(self, famille, grp_idx, delta_ms):
        membres = self.config_groupes_delays[famille][grp_idx]
        if not membres:
            self.txt_adresse_locale1.text = f"Groupe {famille.upper()} {grp_idx+1} vide !"
            return

        # Prend la valeur du 1er membre du groupe et aligne TOUS les membres sur la même valeur
        ref_osc = f"/{famille}/{membres[0]}/dly/dly"
        base = float(self._cache_delays_wing.get(ref_osc, 0.0))
        nouveau = round(max(0.0, min(500.0, base + delta_ms)), 2)

        for num in membres:
            self._appliquer_delay_unitaire(f"/{famille}/{num}", nouveau)

        self.rafraichir_ui_delays()
        self.txt_adresse_locale1.text = f"Grp {famille.upper()} {grp_idx+1} ({membres}) -> {nouveau:.2f} ms"

    def rafraichir_ui_delays(self):
        # 1. Mise à jour des valeurs individuelles (Bus 1..10, Mtx 1..8, Main 1..4)
        for clef_osc, lbl in self._ui_delays_refs.get("indiv", {}).items():
            val = self._cache_delays_wing.get(f"{clef_osc}/dly/dly", None)
            lbl.text = f"{val:.2f}" if val is not None else "--.--"
        for clef_osc, led in self._ui_delays_refs.get("indiv_leds", {}).items():
            clef_on = f"{clef_osc}/dly/on"
            if clef_on in self._cache_on_delays_wing:
                led.background_color = "#2CE154" if self._cache_on_delays_wing[clef_on] else "#E12C48"

        # 2. Mise à jour des champs texte et valeurs des groupes
        for (fam, g_idx), ti in self._ui_delays_refs.get("grp_inputs", {}).items():
            membres = self.config_groupes_delays[fam][g_idx]
            txt_propre = ", ".join(str(x) for x in membres)
            if not ti.focus and ti.text != txt_propre:
                ti.text = txt_propre
            lbl_g = self._ui_delays_refs.get("grp_lbls", {}).get((fam, g_idx))
            if lbl_g:
                if membres:
                    v = self._cache_delays_wing.get(f"/{fam}/{membres[0]}/dly/dly", None)
                    lbl_g.text = f"{v:.2f} ms" if v is not None else "--.-- ms"
                else:
                    lbl_g.text = "Vide"
            btn_oo = self._ui_delays_refs.get("grp_btns_on", {}).get((fam, g_idx))
            if btn_oo and membres:
                clef_on = f"/{fam}/{membres[0]}/dly/on"
                if clef_on in self._cache_on_delays_wing:
                    actif = self._cache_on_delays_wing[clef_on]
                    self._etat_on_groupes_delays[(fam, g_idx)] = actif
                    btn_oo.text = "ON" if actif else "OFF"
                    btn_oo.background_color = "#2CE154" if actif else "#E12C48"

        # 3. Envoi systématique vers le téléphone/iPad (même si la Popup PC est fermée !)
        for fam in ("bus", "mtx", "main"):
            groupes = self.config_groupes_delays.get(fam, [])
            for g_idx, membres in enumerate(groupes):
                if membres:
                    premier_membre = next(iter(membres))
                    v = self._cache_delays_wing.get(f"/{fam}/{premier_membre}/dly/dly", 0.0)
                    actif = self._cache_on_delays_wing.get(f"/{fam}/{premier_membre}/dly/on", True)
                    client2.send_message(f"/delaygrp/{fam}/{g_idx + 1}/val", [round(float(v), 2), 1 if actif else 0])


    _timer_rep_delay = None

    def _demarrer_repetition_delay(self, action_fn):
        self._stopper_repetition_delay()
        action_fn()  # Premier pas immédiat au clic (0.01 ms)
        def _lancer_rapide(dt):
            self._timer_rep_delay = Clock.schedule_interval(lambda dt2: action_fn(), 0.07)
        self._timer_rep_delay = Clock.schedule_once(_lancer_rapide, 0.30)

    def _stopper_repetition_delay(self, *args):
        if self._timer_rep_delay is not None:
            self._timer_rep_delay.cancel()
            self._timer_rep_delay = None

    def basculer_on_off_individuel(self, prefix_osc):
        clef_on = f"{prefix_osc}/dly/on"
        nouvel_etat = not self._cache_on_delays_wing.get(clef_on, True)
        self._cache_on_delays_wing[clef_on] = nouvel_etat
        client3.send_message(f"/%{PYTHON_PORT}{clef_on}", 1 if nouvel_etat else 0)
        self.rafraichir_ui_delays()
        self.txt_adresse_locale1.text = f"{prefix_osc} -> Delay {'ON' if nouvel_etat else 'OFF'}"

    def _creer_ligne_delay_indiv(self, label_txt, prefix_osc):
        ligne = BoxLayout(orientation='horizontal', spacing=3, size_hint_y=None, height=28)

        # Pastille voyant Vert (ON) / Rouge (OFF), cliquable pour basculer individuellement
        actif_init = self._cache_on_delays_wing.get(f"{prefix_osc}/dly/on", True)
        btn_led = Button(
            text="●",
            font_size=14,
            background_normal='',
            background_color="#2CE154" if actif_init else "#E12C48",
            color=(0, 0, 0, 1),
            size_hint_x=0.12
        )
        btn_led.bind(on_press=lambda b, p=prefix_osc: self.basculer_on_off_individuel(p))
        self._ui_delays_refs.setdefault("indiv_leds", {})[prefix_osc] = btn_led

        ligne.add_widget(btn_led)
        ligne.add_widget(Label(text=label_txt, font_size=12, bold=True, halign="left", size_hint_x=0.28))

        lbl_val = Label(text="--.--", font_size=12, color=(0.2, 0.95, 1.0, 1), bold=True, size_hint_x=0.28)
        self._ui_delays_refs["indiv"][prefix_osc] = lbl_val

        btn_moins = Button(text="-", background_normal='', background_color="#2980b9", bold=True, size_hint_x=0.16)
        btn_plus = Button(text="+", background_normal='', background_color="#e67e22", bold=True, size_hint_x=0.16)

        btn_moins.bind(
            on_press=lambda b, p=prefix_osc: self._demarrer_repetition_delay(lambda: self.modifier_delay_individuel(p, -0.01)),
            on_release=self._stopper_repetition_delay
        )
        btn_plus.bind(
            on_press=lambda b, p=prefix_osc: self._demarrer_repetition_delay(lambda: self.modifier_delay_individuel(p, +0.01)),
            on_release=self._stopper_repetition_delay
        )

        ligne.add_widget(lbl_val)
        ligne.add_widget(btn_moins)
        ligne.add_widget(btn_plus)
        return ligne

    _etat_on_groupes_delays = {}  # Mémorise l'état ON/OFF de chaque groupe (famille, grp_idx)

    def basculer_on_off_groupe_delay(self, famille, grp_idx, btn_widget=None):
        membres = self.config_groupes_delays[famille][grp_idx]
        if not membres:
            self.txt_adresse_locale1.text = f"Groupe {famille.upper()} {grp_idx+1} vide !"
            return

        clef = (famille, grp_idx)
        nouvel_etat = not self._etat_on_groupes_delays.get(clef, True)
        self._etat_on_groupes_delays[clef] = nouvel_etat
        val_osc = 1 if nouvel_etat else 0

        for num in membres:
            self._cache_on_delays_wing[f"/{famille}/{num}/dly/on"] = nouvel_etat
            client3.send_message(f"/%{PYTHON_PORT}/{famille}/{num}/dly/on", val_osc)

        self.rafraichir_ui_delays()
        etat_txt = "ON (Actif)" if nouvel_etat else "OFF (Bypass)"
        self.txt_adresse_locale1.text = f"Grp {famille.upper()} {grp_idx+1} ({membres}) -> Delay {etat_txt}"

    def _creer_ligne_groupe_delay(self, famille, grp_idx, titre_grp):
        ligne = BoxLayout(orientation='horizontal', spacing=3, size_hint_y=None, height=34)
        ligne.add_widget(Label(text=titre_grp, font_size=12, bold=True, size_hint_x=0.20))

        membres = self.config_groupes_delays[famille][grp_idx]
        ti = TextInput(
            text=", ".join(str(x) for x in membres),
            font_size=12,
            padding=(4, 4, 4, 4),
            multiline=False,
            write_tab=False,
            size_hint_x=0.25
        )
        ti.bind(focus=lambda inst, val, f=famille, gi=grp_idx: self.maj_definition_groupe_delay(f, gi, inst.text) if not val else None)
        ti.bind(on_text_validate=lambda inst, f=famille, gi=grp_idx: self.maj_definition_groupe_delay(f, gi, inst.text))
        self._ui_delays_refs["grp_inputs"][(famille, grp_idx)] = ti

        lbl_val = Label(text="--.-- ms", font_size=12, color=(0.3, 1.0, 0.4, 1), bold=True, size_hint_x=0.21)
        self._ui_delays_refs["grp_lbls"][(famille, grp_idx)] = lbl_val

        btn_moins = Button(text="-0.01", background_normal='', background_color="#2980b9", bold=True, size_hint_x=0.11)
        btn_plus = Button(text="+0.01", background_normal='', background_color="#e67e22", bold=True, size_hint_x=0.11)

        etat_actuel = self._etat_on_groupes_delays.get((famille, grp_idx), True)
        btn_onoff = Button(
            text="ON" if etat_actuel else "OFF",
            background_normal='',
            background_color="#2CE154" if etat_actuel else "#E12C48",
            color=(0, 0, 0, 1),
            bold=True,
            size_hint_x=0.12
        )
        self._ui_delays_refs.setdefault("grp_btns_on", {})[(famille, grp_idx)] = btn_onoff
        def _clic_grp(delta, f=famille, gi=grp_idx, w_ti=ti, b_oo=btn_onoff):
            self.maj_definition_groupe_delay(f, gi, w_ti.text)
            self._etat_on_groupes_delays[(f, gi)] = True
            b_oo.text = "ON"
            b_oo.background_color = "#2CE154"
            self.modifier_delay_groupe(f, gi, delta)

        def _clic_onoff(b, f=famille, gi=grp_idx, w_ti=ti):
            self.maj_definition_groupe_delay(f, gi, w_ti.text)
            self.basculer_on_off_groupe_delay(f, gi, b)

        btn_moins.bind(
            on_press=lambda b: self._demarrer_repetition_delay(lambda: _clic_grp(-0.01)),
            on_release=self._stopper_repetition_delay
        )
        btn_plus.bind(
            on_press=lambda b: self._demarrer_repetition_delay(lambda: _clic_grp(+0.01)),
            on_release=self._stopper_repetition_delay
        )
        btn_onoff.bind(on_press=_clic_onoff)

        ligne.add_widget(ti)
        ligne.add_widget(lbl_val)
        ligne.add_widget(btn_moins)
        ligne.add_widget(btn_plus)
        ligne.add_widget(btn_onoff)
        return ligne

    def ouvrir_popup_delays_wing(self):
        self._ui_delays_refs = {"indiv": {}, "indiv_leds": {}, "grp_lbls": {}, "grp_inputs": {}, "grp_btns_on": {}}
        root_box = BoxLayout(orientation='vertical', padding=8, spacing=6)

        # Bandeau haut (texte d'aide seul sur toute la largeur, sans bouton qui chevauche)
        lbl_aide = Label(
            text="Pas de 0.01 ms (appui maintenu pour défilement rapide). Les doublons entre groupes d'une même famille sont retirés automatiquement.",
            font_size=12,
            halign="left",
            valign="middle",
            text_size=(1120, None),
            size_hint_y=None,
            height=30
        )
        root_box.add_widget(lbl_aide)

        # Zone principale : 3 colonnes individuelles + 1 large colonne Groupes
        cols = BoxLayout(orientation='horizontal', spacing=8)

        # Colonne 1 : Bus 1 à 10
        col_bus = BoxLayout(orientation='vertical', spacing=3, padding=4, size_hint_x=0.22)
        col_bus.add_widget(Label(text="BUS 1 à 10 (ms)", bold=True, color=(1, 0.6, 0.1, 1), size_hint_y=None, height=26))
        for i in range(1, 11):
            col_bus.add_widget(self._creer_ligne_delay_indiv(f"Bus {i}", f"/bus/{i}"))
        col_bus.add_widget(Widget())

        # Colonne 2 : Matrices 1 à 8
        col_mtx = BoxLayout(orientation='vertical', spacing=3, padding=4, size_hint_x=0.22)
        col_mtx.add_widget(Label(text="MATRICES 1 à 8", bold=True, color=(1, 0.6, 0.1, 1), size_hint_y=None, height=26))
        for i in range(1, 9):
            col_mtx.add_widget(self._creer_ligne_delay_indiv(f"MX {i}", f"/mtx/{i}"))
        col_mtx.add_widget(Widget())

        # Colonne 3 : Mains 1 à 4 + Bouton "Lire la Wing" juste en dessous
        col_main = BoxLayout(orientation='vertical', spacing=6, padding=4, size_hint_x=0.20)
        col_main.add_widget(Label(text="MAINS 1 à 4", bold=True, color=(1, 0.6, 0.1, 1), size_hint_y=None, height=26))
        for i in range(1, 5):
            col_main.add_widget(self._creer_ligne_delay_indiv(f"Main {i}", f"/main/{i}"))

        btn_lire = Button(
            text="Lire la Wing",
            background_normal='',
            background_color="#16a085",
            bold=True,
            size_hint_y=None,
            height=46
        )
        btn_lire.bind(on_press=lambda b: threading.Thread(target=self.lire_tous_delays_wing, daemon=True).start())
        col_main.add_widget(btn_lire)
        col_main.add_widget(Widget())


        # Colonne 4 : Groupes (3 Bus + 4 Matrices + 2 Mains)
        col_grp = BoxLayout(orientation='vertical', spacing=4, padding=6, size_hint_x=0.36)
        with col_grp.canvas.before:
            Color(0.14, 0.17, 0.24, 1)
            rect_g = Rectangle(pos=col_grp.pos, size=col_grp.size)
        col_grp.bind(pos=lambda inst, val, r=rect_g: setattr(r, 'pos', val),
                     size=lambda inst, val, r=rect_g: setattr(r, 'size', val))

        col_grp.add_widget(Label(text="GROUPES BUS (1..10)", bold=True, color=(0.3, 0.9, 1.0, 1), size_hint_y=None, height=24))
        for g in range(3):
            col_grp.add_widget(self._creer_ligne_groupe_delay("bus", g, f"Grp Bus {g+1}:"))

        col_grp.add_widget(Label(text="GROUPES MATRICES (1..8)", bold=True, color=(0.3, 0.9, 1.0, 1), size_hint_y=None, height=24))
        for g in range(4):
            col_grp.add_widget(self._creer_ligne_groupe_delay("mtx", g, f"Grp MX {g+1}:"))

        col_grp.add_widget(Label(text="GROUPES MAINS (1..4)", bold=True, color=(0.3, 0.9, 1.0, 1), size_hint_y=None, height=24))
        for g in range(2):
            col_grp.add_widget(self._creer_ligne_groupe_delay("main", g, f"Grp Main {g+1}:"))
        col_grp.add_widget(Widget())

        cols.add_widget(col_bus)
        cols.add_widget(col_mtx)
        cols.add_widget(col_main)
        cols.add_widget(col_grp)
        root_box.add_widget(cols)

        btn_fermer = Button(text="Fermer", size_hint_y=None, height=38, background_normal='', background_color="#34495e")
        root_box.add_widget(btn_fermer)

        pop = Popup(
            title="Gestionnaire Complet des Delays Wing (Individuels & Groupes)",
            content=root_box,
            size_hint=(None, None),
            size=(1180, 560),
            auto_dismiss=False
        )

        def fermer_delays(instance):
            self._ui_delays_refs = {"indiv": {}, "indiv_leds": {}, "grp_lbls": {}, "grp_inputs": {}, "grp_btns_on": {}}
            self._stopper_repetition_delay()
            pop.dismiss()

        btn_fermer.bind(on_press=fermer_delays)
        self.rafraichir_ui_delays()
        pop.open()
        threading.Thread(target=self.lire_tous_delays_wing, daemon=True).start()


    pistes_usb_test = list((1, 2, 3, 4, 5, 6, 7, 8, 9, 10))
    _ecoute_osc_usb = False
    _lbl_debug_usb = None
    _usb_pos_s = 0.0
    _usb_total_s = 0.0
    _usb_song_nom = "Aucun morceau"
    _usb_actstate = "STOP"
    _ui_usb_refs = {}
    _timer_abonnement_usb = None

    def _formater_mmss(self, secondes):
        s = max(0, int(round(float(secondes))))
        return f"{s // 60:02d}:{s % 60:02d}"

    def _rafraichir_lecteur_usb_ui(self):
        refs = self._ui_usb_refs
        if not refs:
            return
        tot = max(0.0, self._usb_total_s)
        pos = max(0.0, min(tot, self._usb_pos_s)) if tot > 0 else max(0.0, self._usb_pos_s)
        reste = max(0.0, tot - pos)

        if "lbl_titre_song" in refs:
            nom = self._usb_song_nom.strip() if self._usb_song_nom.strip() else "En attente de lecture..."
            refs["lbl_titre_song"].text = f"[{self._usb_actstate}]  {nom}"

        if "prog_bar" in refs:
            refs["prog_bar"].max = tot if tot > 0 else 100.0
            refs["prog_bar"].value = pos

        if "lbl_temps" in refs:
            refs["lbl_temps"].text = (
                f"Écoulé : {self._formater_mmss(pos)}   |   "
                f"Durée : {self._formater_mmss(tot)}   |   "
                f"Reste : -{self._formater_mmss(reste)}"
            )

        if "btn_pause" in refs:
            btn_p = refs["btn_pause"]
            if self._usb_actstate == "PAUSE":
                btn_p.text = "REPRISE"
                btn_p.background_color = "#2ecc71"
            else:
                btn_p.text = "PAUSE"
                btn_p.background_color = "#f39c12"

    def basculer_pause_usb_wing(self):
        if self._usb_actstate == "PAUSE":
            client3.send_message(f"/%{PYTHON_PORT}/play/$action", ["PLAY"])
            self._usb_actstate = "PLAY"
            self.txt_adresse_locale1.text = "Lecture USB reprise"
        else:
            client3.send_message(f"/%{PYTHON_PORT}/play/$action", ["PAUSE"])
            self._usb_actstate = "PAUSE"
            self.txt_adresse_locale1.text = "Lecture USB en Pause"
        self._rafraichir_lecteur_usb_ui()

    def interroger_usb_wing(self):
        self._ecoute_osc_usb = True
        client3.send_message(f"/%{PYTHON_PORT}/*S", None)
        for node in ("/play/$song", "/play/$total", "/play/$pos", "/play/$actstate"):
            client3.send_message(f"/%{PYTHON_PORT}{node}", None)

    def lancer_son_usb_wing(self, num_piste):
        self._ecoute_osc_usb = True
        saisie = str(num_piste).strip()
        if not saisie.isdigit():
            self.txt_adresse_locale1.text = "Erreur : indiquez le n° de piste dans la playlist USB (1, 2, 3...)"
            return

        idx = max(1, int(saisie))
        client3.send_message(f"/%{PYTHON_PORT}/*S", None)
        client3.send_message(f"/%{PYTHON_PORT}/play/$actionidx", [idx])
        time.sleep(0.1)
        client3.send_message(f"/%{PYTHON_PORT}/play/$action", ["PLAY"])
        Clock.schedule_once(lambda dt: self.interroger_usb_wing(), 0.35)
        self.txt_adresse_locale1.text = f"Piste USB #{idx} lancée -> AUX 2 (CH 42)"

    def stopper_son_usb_wing(self):
        client3.send_message(f"/%{PYTHON_PORT}/play/$action", ["STOP"])
        self._usb_actstate = "STOP"
        self._usb_pos_s = 0.0
        self._rafraichir_lecteur_usb_ui()
        self.txt_adresse_locale1.text = "Lecture USB Stoppée"

    def ouvrir_popup_sons_usb(self):
        self._ecoute_osc_usb = True
        self._ui_usb_refs = {}
        box = BoxLayout(orientation='vertical', padding=12, spacing=8)

        # Zone lecteur en direct : Titre + Barre de progression + Temps restant
        carte_lecteur = BoxLayout(orientation='vertical', padding=8, spacing=6, size_hint_y=None, height=110)
        with carte_lecteur.canvas.before:
            Color(0.14, 0.17, 0.24, 1)
            rect_l = Rectangle(pos=carte_lecteur.pos, size=carte_lecteur.size)
        carte_lecteur.bind(pos=lambda inst, val, r=rect_l: setattr(r, 'pos', val),
                           size=lambda inst, val, r=rect_l: setattr(r, 'size', val))

        lbl_titre_song = Label(
            text=f"[{self._usb_actstate}]  {self._usb_song_nom}",
            bold=True,
            font_size=14,
            color=(0.2, 0.95, 1.0, 1),
            size_hint_y=None,
            height=26
        )
        prog_bar = ProgressBar(max=100, value=0, size_hint_y=None, height=18)
        lbl_temps = Label(
            text="Écoulé : 00:00   |   Durée : 00:00   |   Reste : -00:00",
            font_size=13,
            bold=True,
            color=(1.0, 0.85, 0.3, 1),
            size_hint_y=None,
            height=24
        )
        carte_lecteur.add_widget(lbl_titre_song)
        carte_lecteur.add_widget(prog_bar)
        carte_lecteur.add_widget(lbl_temps)
        box.add_widget(carte_lecteur)

        self._ui_usb_refs["lbl_titre_song"] = lbl_titre_song
        self._ui_usb_refs["prog_bar"] = prog_bar
        self._ui_usb_refs["lbl_temps"] = lbl_temps

        # Les 10 pistes favorites mémorisées dans le projet (2 colonnes de 5)
        inputs_pistes = [None] * 10
        couleurs = [
            "#2980b9", "#27ae60", "#e67e22", "#9b59b6", "#16a085",
            "#2980b9", "#27ae60", "#e67e22", "#9b59b6", "#16a085"
        ]

        grille_pistes = BoxLayout(orientation='horizontal', spacing=14, size_hint_y=None, height=220)
        col_gauche = BoxLayout(orientation='vertical', spacing=5)
        col_droite = BoxLayout(orientation='vertical', spacing=5)

        for i in range(10):
            ligne = BoxLayout(orientation='horizontal', spacing=6, size_hint_y=None, height=38)
            lbl = Label(text=f"Piste {i+1:02d} :", bold=True, size_hint_x=0.32)
            txt_piste = TextInput(
                text=str(self.pistes_usb_test[i]),
                multiline=False,
                write_tab=False,
                use_bubble=True,
                size_hint_x=0.24
            )
            inputs_pistes[i] = txt_piste
            btn_play = Button(
                text=f"PLAY {i+1}",
                background_normal='',
                background_color=couleurs[i],
                bold=True,
                size_hint_x=0.44
            )
            btn_play.bind(on_press=lambda b, ti=txt_piste: self.lancer_son_usb_wing(ti.text))
            ligne.add_widget(lbl)
            ligne.add_widget(txt_piste)
            ligne.add_widget(btn_play)

            if i < 5:
                col_gauche.add_widget(ligne)
            else:
                col_droite.add_widget(ligne)

        grille_pistes.add_widget(col_gauche)
        grille_pistes.add_widget(col_droite)
        box.add_widget(grille_pistes)


        # Barre de transport : Pause/Reprise + Stop + Fermer
        barre_bas = BoxLayout(orientation='horizontal', spacing=8, size_hint_y=None, height=48)
        btn_pause = Button(
            text="REPRISE" if self._usb_actstate == "PAUSE" else "PAUSE",
            background_normal='',
            background_color="#2ecc71" if self._usb_actstate == "PAUSE" else "#f39c12",
            color=(0, 0, 0, 1),
            bold=True
        )
        btn_stop = Button(text="STOP USB", background_normal='', background_color="#E12C48", bold=True)
        btn_fermer = Button(text="Fermer", background_normal='', background_color="#34495e")

        self._ui_usb_refs["btn_pause"] = btn_pause
        barre_bas.add_widget(btn_pause)
        barre_bas.add_widget(btn_stop)
        barre_bas.add_widget(btn_fermer)
        box.add_widget(barre_bas)

        pop = Popup(
            title="Lecteur Playlist USB Wing     NE PAS OUBLIER D'OUVRIR LA PLAYLIST",
            content=box,
            size_hint=(None, None),
            size=(760, 460),
            auto_dismiss=False
        )

        # Maintient l'abonnement OSC actif toutes les 4s tant que la popup est ouverte
        if self._timer_abonnement_usb is not None:
            self._timer_abonnement_usb.cancel()
        self._timer_abonnement_usb = Clock.schedule_interval(lambda dt: self.interroger_usb_wing(), 4.0)

        def fermer(instance):
            for i in range(10):
                if inputs_pistes[i].text.strip().isdigit():
                    self.pistes_usb_test[i] = int(inputs_pistes[i].text.strip())
            if self._timer_abonnement_usb is not None:
                self._timer_abonnement_usb.cancel()
                self._timer_abonnement_usb = None
            self._ecoute_osc_usb = False
            self._ui_usb_refs = {}
            pop.dismiss()

        btn_pause.bind(on_press=lambda b: self.basculer_pause_usb_wing())
        btn_stop.bind(on_press=lambda b: self.stopper_son_usb_wing())
        btn_fermer.bind(on_press=fermer)

        self.interroger_usb_wing()
        self._rafraichir_lecteur_usb_ui()
        pop.open()

    def ouvrir_popup(self, dt):
        # 1. Lister automatiquement les projets (.json) dans le dossier du script
        dossier_script = os.path.dirname(os.path.abspath(__file__))
        dossier_projets = os.path.join(dossier_script, "Projets")
        os.makedirs(dossier_projets, exist_ok=True)
        projets_set = set()
        for d in (dossier_script, dossier_projets):
            if os.path.isdir(d):
                for fichier in os.listdir(d):
                    if fichier.endswith(".json") and "WING_BACKUP" not in fichier and fichier != "wing_routing_backup.json":
                        projets_set.add(fichier[:-5])
        projets_trouves = sorted(projets_set)
        if not projets_trouves:
            projets_trouves = ["Default"]

        contenu = BoxLayout(orientation='vertical', padding=10, spacing=5)
        contenu.add_widget(Label(text="Choisir un projet ou créer NEW", size_hint=(1, 0.6)))

        spinner_projets = Spinner(
            text="Projets existants...",
            values=projets_trouves,
            size_hint=(1, 1.1)
        )
        contenu.add_widget(spinner_projets)

        btn_popup_load = Button(text="Load", size_hint_y=None, height=40, background_color="#2ecc71")
        contenu.add_widget(btn_popup_load)

        contenu.add_widget(Label(text="Nom du Projet (Load ou NEW)", size_hint=(1, 0.6)))
        popintxt_projet = TextInput(
            size_hint=(1, 1.1),
            text=next(iter(projets_trouves), "Default"),
            write_tab=False,
            multiline=False
        )
        contenu.add_widget(popintxt_projet)

        def on_choix_projet(spinner, texte):
            popintxt_projet.text = texte
        spinner_projets.bind(text=on_choix_projet)

        contenu.add_widget(Label(text="Nombre d'enceintes", size_hint=(1, 0.6)))
        popintxt_nbenceinte = TextInput(size_hint=(1, 1.1), text="5", write_tab=False, multiline=False)
        contenu.add_widget(popintxt_nbenceinte)

        contenu.add_widget(Label(text="IP_Wing", size_hint=(1, 0.6)))
        popintxt_IP_Wing = TextInput(size_hint=(1, 1.1), text="192.168.1.14", write_tab=False, multiline=False)
        contenu.add_widget(popintxt_IP_Wing)

        btn_popup_NEW = Button(text="NEW", size_hint_y=None, height=40)
        contenu.add_widget(btn_popup_NEW)

        popup = Popup(
            title="Message de bienvenue",
            content=contenu,
            size_hint=(None, None),
            size=(420, 480),
            auto_dismiss=True
        )

        def action_popup_load(instance):
            self.nomduprojet = popintxt_projet.text.strip()
            self.nb_enceinte = popintxt_nbenceinte.text
            self.WING_IP = popintxt_IP_Wing.text
            self.action_valid_popup_load()
            popup.dismiss()

        def executer_creation_new():
            self.nomduprojet = popintxt_projet.text.strip()
            self.nb_enceinte = popintxt_nbenceinte.text
            self.WING_IP = popintxt_IP_Wing.text
            self.action_valid_popup_NEW()
            popup.dismiss()

        def action_popup_NEW(instance):
            nom_saisi = popintxt_projet.text.strip()
            if not nom_saisi:
                return

            if os.path.exists(self._chemin_projet_json(nom_saisi)):
                box_confirm = BoxLayout(orientation='vertical', padding=10, spacing=10)
                box_confirm.add_widget(Label(
                    text=f"Le projet '{nom_saisi}' existe déjà !\nVoulez-vous vraiment l'écraser ?",
                    halign="center"
                ))
                btn_row = BoxLayout(orientation='horizontal', spacing=10, size_hint_y=None, height=45)
                btn_oui = Button(text="OUI (Écraser)", background_color="#E12C48")
                btn_non = Button(text="NON (Annuler)", background_color="#2ecc71")
                btn_row.add_widget(btn_oui)
                btn_row.add_widget(btn_non)
                box_confirm.add_widget(btn_row)

                popup_confirm = Popup(
                    title="Confirmation requise",
                    content=box_confirm,
                    size_hint=(None, None),
                    size=(380, 200),
                    auto_dismiss=False
                )

                def confirmer_ecrasement(btn):
                    popup_confirm.dismiss()
                    executer_creation_new()

                btn_oui.bind(on_press=confirmer_ecrasement)
                btn_non.bind(on_press=popup_confirm.dismiss)
                popup_confirm.open()
            else:
                executer_creation_new()

        btn_popup_load.bind(on_press=action_popup_load)
        btn_popup_NEW.bind(on_press=action_popup_NEW)
        popup.open()




class RotationOSCsauvpreset(App):
    def build(self):
        self.title = "RotationOSCsauvpreset"
        return RotaView()


if __name__ == "__main__":
    RotationOSCsauvpreset().run()
