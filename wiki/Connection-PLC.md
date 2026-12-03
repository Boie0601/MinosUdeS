# Connexion au PLC Siemens avec TIA Portal V20

Cette procédure explique comment se connecter au PLC Siemens du robot à l'aide de TIA Portal V20 via l'un des deux ports Ethernet externes.

## Prérequis

- TIA Portal V20 installé sur l'ordinateur.
- Projet TIA Portal du robot.
- Câble Ethernet.
- Accès à l'un des ports Ethernet externes du robot.

## Architecture réseau

L'ordinateur peut être connecté au réseau local du robot en utilisant l'un des deux ports Ethernet externes.

[Architecture TCP/IP Ethernet](Architecture-Ethernet)

## Connexion physique

1. Brancher un câble Ethernet entre l'ordinateur et l'un des ports Ethernet externes du robot.
2. Vérifier que la connexion réseau est active sur l'ordinateur.
3. S'assurer que l'ordinateur se trouve sur le même sous-réseau que le PLC.
<img width="781" height="320" alt="image" src="https://github.com/user-attachments/assets/cd359ba7-531f-4f96-a36d-019ad20a2e18" />


## Ouvrir le projet TIA Portal

1. Ouvrir **TIA Portal V20**.
2. Charger le projet du robot.
3. Attendre le chargement complet du projet.
- [PLC TIA Portal V20 Programme](PLC-programme) 

## Sélectionner l'interface réseau

1. Dans TIA Portal, sélectionner :

   ```
   Online > Go online
   ```

2. Dans la section **PG/PC Interface**, sélectionner la carte réseau Ethernet utilisée pour la connexion au robot.

3. Cliquer sur **Start search**.

## Détection du PLC

1. Attendre la fin de la recherche des appareils accessibles.
2. Repérer le PLC Siemens dans la liste des appareils détectés.
3. Vérifier :
   - L'adresse IP.
   - Le nom PROFINET.
   - Le type de PLC détecté.

## Connexion au PLC

### Méthode 1 - À partir de l'arborescence du projet

1. Dans l'arborescence du projet, sélectionner le PLC.
2. Faire un clic droit sur le PLC.
3. Sélectionner :

   ```
   Go online
   ```

4. Confirmer l'interface réseau proposée.

### Méthode 2 - Depuis Online & Diagnostics

1. Sélectionner le PLC.
2. Ouvrir l'onglet **Online & Diagnostics**.
3. Cliquer sur **Go online**.

## Vérification de la connexion

La connexion est établie lorsque :

- L'icône du PLC apparaît en vert.
- Le statut **Online** est affiché.
- Les variables, blocs et diagnostics deviennent accessibles.

## Téléchargement du programme

Pour transférer le projet vers le PLC :

1. Sélectionner le PLC dans l'arborescence du projet.
2. Cliquer sur :

   ```
   Download to device
   ```

3. Sélectionner le PLC détecté.
4. Cliquer sur **Load**.
5. Lorsque demandé, démarrer le PLC en mode **RUN**.

## Dépannage

| Problème | Solution |
|-----------|-----------|
| Aucun appareil détecté | Vérifier le câble Ethernet et la carte réseau sélectionnée |
| PLC non détecté | Vérifier les adresses IP et le sous-réseau |
| Échec de connexion | Désactiver temporairement le pare-feu Windows et réessayer |
| Mauvais PLC détecté | Vérifier l'adresse IP configurée dans le projet |
| Impossible de télécharger le programme | Comparer la configuration matérielle du projet avec celle du PLC |

## Notes

- Les deux ports Ethernet externes donnent accès au réseau interne du robot.
- Aucune configuration supplémentaire n'est normalement requise pour accéder au PLC à partir de ces ports.