import socket
import struct
import time

HOST = "127.0.0.1"
PORT = 8080

def start_mock_plc():
    print(f"[*] Tentative de connexion au serveur ROS sur {HOST}:{PORT}...")
    
    while True:
        try:
            # 1. Création de la socket client
            client_sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            client_sock.connect((HOST, PORT))
            print(f"[+] Connecté au serveur ROS !")
            
            # Optionnel : rendre non-bloquant pour la lecture
            client_sock.setblocking(False)

            while True:
                # --- 1. ENVOI VERS ROS ---
                can_id_l, pos_deg_l, pos_rad_l, spd_erpm_l, temp_c_l, err_l = 1, 1034, 365, 1298, 25, 0
                can_id_r, pos_deg_r, pos_rad_r, spd_erpm_r, temp_c_r, err_r = 2, 2034, 2365, 2298, 28, 0

                payload_to_ros = struct.pack(
                    "=IiiihHIiiihH",
                    can_id_l, int(pos_deg_l), int(pos_rad_l), int(spd_erpm_l), int(temp_c_l), int(err_l),
                    can_id_r, int(pos_deg_r), int(pos_rad_r), int(spd_erpm_r), int(temp_c_r), int(err_r)
                )
                client_sock.sendall(payload_to_ros)

                # --- 2. LECTURE DEPUIS ROS ---
                try:
                    data_from_ros = client_sock.recv(8)
                    if data_from_ros:
                        v_l_in, v_r_in = struct.unpack("<ff", data_from_ros)
                        print(f"   [REÇU de ROS] Roue G: {v_l_in:.2f} eRPM | Roue D: {v_r_in:.2f} eRPM")
                except (BlockingIOError, socket.timeout):
                    pass

                time.sleep(0.1) # 10Hz
                
        except (ConnectionRefusedError, ConnectionResetError, BrokenPipeError):
            print("[-] Serveur ROS introuvable ou déconnecté. Nouvelle tentative dans 2s...")
            client_sock.close()
            time.sleep(2)
        except Exception as e:
            print(f"[!] Erreur imprévue : {e}")
            client_sock.close()
            break

if __name__ == "__main__":
    start_mock_plc()
