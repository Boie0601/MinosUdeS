import socket
import struct
import time

HOST = "127.0.0.1"
PORT = 8080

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
                # --- 1. ENVOI VERS ROS ---
                can_id_l, pos_deg_l, pos_rad_l, spd_erpm_l, temp_c_l, err_l = 1, 1034, 365, 1298, 25, 0
                can_id_r, pos_deg_r, pos_rad_r, spd_erpm_r, temp_c_r, err_r = 2, 2034, 2365, 2298, 28, 0

                # Note : Assure-toi que les valeurs sont des entiers (int)
                payload_to_ros = struct.pack(
                    "=IiiihHIiiihH",
                    can_id_l, int(pos_deg_l), int(pos_rad_l), int(spd_erpm_l), int(temp_c_l), int(err_l),
                    can_id_r, int(pos_deg_r), int(pos_rad_r), int(spd_erpm_r), int(temp_c_r), int(err_r)
                )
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
                    #print(f"Rien recu")
                    pass

                time.sleep(0.1) # Fréquence de 10Hz
                
        except (ConnectionResetError, BrokenPipeError):
            print("[-] Le nœud ROS s'est déconnecté.")
        finally:
            conn.close()

if __name__ == "__main__":
    start_mock_plc()

