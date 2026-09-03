import socket
import struct
import time
import threading

IPC_IP = "192.168.0.2" 
PORT = 2000
MSG_SIZE_OUT = 40  
MSG_SIZE_IN = 8  

def receiver(sock):
    print("Réception démarrée...")
    while True:
        try:
            data = sock.recv(1024)
            if not data:
                break
            
            if len(data) >= MSG_SIZE_IN:
                v_l, v_r = struct.unpack(">ii", data[:MSG_SIZE_IN])
                print(f"[REÇU de l'IPC] Left: {v_l}, Right: {v_r}")
        except Exception as e:
            print(f"Erreur réception: {e}")
            break

def run_simulator():
    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    
    print(f"Tentative de connexion à l'IPC sur {IPC_IP}:{PORT}...")
    try:
        sock.connect((IPC_IP, PORT))
        print("Connecté à l'IPC !")
    except Exception as e:
        print(f"Impossible de se connecter: {e}")
        return

    threading.Thread(target=receiver, args=(sock,), daemon=True).start()

    print("Envoi de données simulées à 1ms...")
    fake_data = struct.pack(">IiiihHIiiihH", 0, 100, 100, 50, 0, 0, 0, 100, 100, 50, 0, 0)
    
    try:
        while True:
            start_time = time.perf_counter()
            
            sock.sendall(fake_data)
            
            while (time.perf_counter() - start_time) < 0.001:
                pass 
                
    except KeyboardInterrupt:
        print("Arrêt du simulateur.")
    finally:
        sock.close()

if __name__ == "__main__":
    run_simulator()
