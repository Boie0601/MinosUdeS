import socket
import struct
import time
import threading

# Configuration (Mets l'IP de ton IPC ici)
IPC_IP = "192.168.0.2" 
PORT = 2000
MSG_SIZE_OUT = 40  # Ce que le PLC envoie (40 octets)
MSG_SIZE_IN = 8    # Ce que le PLC reçoit (2 entiers = 8 octets)

def receiver(sock):
    """Boucle qui affiche ce que l'IPC envoie au PLC"""
    print("Réception démarrée...")
    while True:
        try:
            data = sock.recv(1024)
            if not data:
                break
            
            # Si on reçoit 8 octets (ton format >ii)
            if len(data) >= MSG_SIZE_IN:
                v_l, v_r = struct.unpack(">ii", data[:MSG_SIZE_IN])
                print(f"[REÇU de l'IPC] Left: {v_l}, Right: {v_r}")
        except Exception as e:
            print(f"Erreur réception: {e}")
            break

def run_simulator():
    # 1. Connexion à ton IPC
    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    
    print(f"Tentative de connexion à l'IPC sur {IPC_IP}:{PORT}...")
    try:
        sock.connect((IPC_IP, PORT))
        print("Connecté à l'IPC !")
    except Exception as e:
        print(f"Impossible de se connecter: {e}")
        return

    # 2. Lancer le thread de réception
    threading.Thread(target=receiver, args=(sock,), daemon=True).start()

    # 3. Boucle d'envoi à 1ms (1000Hz)
    print("Envoi de données simulées à 1ms...")
    # Format: >IiiihHIiiihH (40 octets comme ton décodeur attend)
    fake_data = struct.pack(">IiiihHIiiihH", 0, 100, 100, 50, 0, 0, 0, 100, 100, 50, 0, 0)
    
    try:
        while True:
            start_time = time.perf_counter()
            
            sock.sendall(fake_data)
            
            # Contrôle précis du timing (1ms)
            while (time.perf_counter() - start_time) < 0.001:
                pass 
                
    except KeyboardInterrupt:
        print("Arrêt du simulateur.")
    finally:
        sock.close()

if __name__ == "__main__":
    run_simulator()
