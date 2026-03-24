import socket
import struct
import time

HOST = "127.0.0.1"
PORT = 65432

def start_mock_plc():
    # Configuration de la socket serveur
    server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server.bind((HOST, PORT))
    server.listen(1)
    print(f"[*] Simulateur PLC prêt sur {HOST}:{PORT}")

    while True:
        print("[*] En attente de connexion du nœud ROS...")
        conn, addr = server.accept()
        print(f"[+] Connecté à : {addr}")
        
        # On rend la lecture non-bloquante pour ne pas figer le simulateur
        conn.setblocking(False)

        try:
            while True:
                # --- 1. ENVOI VERS ROS (Simule le retour capteur du PLC) ---
                # Format: Left_RPM (float), Right_RPM (float), Emergency (float)
                v_l_out, v_r_out, emergency = 432325, 523453, 1.0
                payload_to_ros = struct.pack("<fff", v_l_out, v_r_out, emergency)
                conn.sendall(payload_to_ros)

                # --- 2. LECTURE DEPUIS ROS (Lit les commandes envoyées par ROS) ---
                try:
                    # Votre code ROS envoie 8 octets (2 floats : v_left, v_right)
                    data_from_ros = conn.recv(8)
                    if data_from_ros:
                        v_l_in, v_r_in = struct.unpack("<ff", data_from_ros)
                        print(f"   [REÇU de ROS] Roue G: {v_l_in:.2f} RPM | Roue D: {v_r_in:.2f} RPM")
                except (BlockingIOError, socket.timeout):
                    # Pas de données reçues à cet instant, on continue
                    print(f"Rien recu")
                    pass

                time.sleep(0.1) # Fréquence de 10Hz
                
        except (ConnectionResetError, BrokenPipeError):
            print("[-] Le nœud ROS s'est déconnecté.")
        finally:
            conn.close()

if __name__ == "__main__":
    start_mock_plc()

