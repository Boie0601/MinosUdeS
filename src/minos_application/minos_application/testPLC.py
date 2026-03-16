import socket
import struct
import time

HOST = "127.0.0.1"
PORT = 65432

def start_server():
    # Création de la socket avec option de réutilisation du port
    server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server.bind((HOST, PORT))
    server.listen(1)
    print(f"[*] Serveur PLC simulé sur {HOST}:{PORT}")

    while True:
        print("[*] En attente de connexion du nœud ROS...")
        conn, addr = server.accept()
        print(f"[+] Connecté par {addr}")
        
        try:
            while True:
                # 1. ENVOI AU NŒUD ROS (3 floats : V_L, V_R, Emergency)
                # Change 0.0 en 1.0 ici pour tester l'urgence
                v_l, v_r, emergency = 5, 3, 1.0 
                payload_send = struct.pack("<fff", v_l, v_r, emergency)
                conn.sendall(payload_send)

                # 2. RÉCEPTION DU NŒUD ROS (Ton code envoie 2 floats : V_L, V_R)
                # On utilise un timeout court pour ne pas bloquer si ROS n'envoie rien
                conn.settimeout(0.1)
                try:
                    data_recv = conn.recv(8)
                    if data_recv:
                        v_in_l, v_in_r = struct.unpack("<ff", data_recv)
                        print(f"   -> Reçu de ROS: L={v_in_l:.2f} R={v_in_r:.2f} | Envoyé: Emer={emergency}")
                except socket.timeout:
                    pass # C'est normal si ROS n'envoie rien à cet instant

                time.sleep(0.1) # Fréquence 10Hz
                
        except (ConnectionResetError, BrokenPipeError):
            print("[-] Le nœud ROS s'est déconnecté.")
        finally:
            conn.close()

if __name__ == "__main__":
    start_server()

