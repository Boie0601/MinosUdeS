# Guide de déverminage

Cette section n'es pas une liste exhaustive de tout les problèmes possible, c'est plutôt une liste des problèmes les plus commun ainsi qu'un guide pour des problèmes plus général. 

## Vérification préopérationnel
Voici les vérifications à faire suite à la mise sous tension de la plateforme. Ce sont des vérifications visuel qui permettent un bon fonctionnement durant votre session.

1. Valider le bon fonctionnement de l'ordinateur embarqué à l'aide de ses DEL.
2. Confirmer que les DEL des deux moteurs sont allumées.
3. Valider que tout les DEL du PLC sont allumé de couleur verte.

## Problème d'alimentation générale
### Pas de tension 48 V

1. Vérifier que le disjoncteur **30 A** est enclenché.
    - **Oui :** Prochaine étape.
    - **Non :** Essayer de le réenclencher.

2. Vérifier qu'il y a une tension de au moins **45 V** à l'entrée du disjoncteur **30 A**.
    - **Oui :** Étape 1.
    - **Non :** Prochaine étape.

3. Valider que les deux batteries sont bien inséré dans le réceptacle.
    - **Oui :** Prochaine étape.
    - **Non :** Bien pousser dessus.

4. Valider les connections entre le disjoncteur et le receptable à batterie.
    - **Correct :** Prochaine étape.
    - **Défectueux :** Bien sécuriser le fillage.

5. Valider que la batterie est chargé pesant sur le bouton test.
    - **Correct :** Refaire la boucle.
    - **Pas correct :** Charger les batteries.

### Pas de tension 24 V

1. Vérifier que le disjoncteur **10 A** est enclenché.
    - **Oui :** Prochaine étape.
    - **Non :** Essayer de le réenclencher.

2. Vérifier qu'il y a une tension de au moins **45 V** à l'entrée du disjoncteur **10 A**.
    - **Oui :** Étape 1.
    - **Non :** Faire les étapes de "Pas de tension 48V".

3. Vérifier le câblage entre la sortie du disjoncteur **10 A** et l'entrée du convertisseur.
    - **Correct :** Prochaine étape.
    - **Pas correct :** Refaire le câblage.

4. En étant hors tension, déconnecter les charges du convertisseur et remettre sous tension. Ensuite, tester la tension de sortie.
    - **Correct :** Réalimenter chaque sous circuit **24 V** pour identifier le fautif.
    - **Pas correct :** Prochaine étape.

5. Sortir le convertisseur du panneau. Avec une source de laboratoire, lui mettre 48 V et valider la sortie qui devrait être d'environ 24 V.
    - **Correct :** Refaire les étapes précédente.
    - **Pas correct :** Le convertisseur est brisé.

### Équipement 24 V n'est pas alimenté

1. Vérifier que le convertisseur est fonctionnel en regardant la DEL verte.
    - **Oui :** Prochaine étape.
    - **Non :** Faire les étapes de "Pas de tension 24 V".

2. Vérifier le câblage entre le convertisseur et la fusible.
    - **Oui :** Prochaine étape.
    - **Non :** Après avoir mis le convertisseur hors tension, refaire les branchements.

3. Valider qu'il y a **24 V** à l'entrée de la fusible associé à votre équipement.
    - **Oui :** Prochaine étape.
    - **Non :** Étape précédente.

4. Vérifier la continuité de la fusible.
    - **Correct :** Prochaine étape.
    - **Pas correct :** Changer la fusible.

5. Vérifier le câblage entre l'équipement et la fusible.
    - **Correct :** Prochaine étape.
    - **Pas correct :** Refaire les branchements.

6. Sortir la composante du panneau, et la testé avec une source de laboratoire 24V.
    - **Correct :** Refaire les étapes précédente.
    - **Pas correct :** La composante est brisé.

## Problèmes de moteur CubeMars
### La DEL d'alimentation n'est pas allumée

1. Valider qu'il y a une tension suffisante à l'entrée du disjoncteur **20 A**.
    - **Oui :** Prochaine étape.
    - **Non :** Voir les problèmes d'alimentation.

2. Vérifier que le disjoncteur **20 A** est enclenché.
    - **Oui :** Prochaine étape.
    - **Non :** Essayer de le réenclencher.

3. Confirmer que les relais de sécurité est temporisé, celui-ci va allumer un DEL orange.
    - **Oui :** Prochaine étape.
    - **Non :** Le robot est en alarme, réarmer son système de sécurité.

4. Valider qu'il y a une tension suffisante au bornier du moteur fautif.
    - **Oui :** Prochaine étape.
    - **Non :** Vérifier le câblage en le bornier et les relais de sécurité.

5. Vérifier que le connecteur est bien enfoncé dans le moteur.
    - **Oui :** Prochaine étape.
    - **Non :** Avec le disjoncteur désenclenché, enlever et remettre le connecteur. Ensuite, enclencher le disjoncteur.

6. Vérifier si ce n'est pas le moteur en inversant le moteur défectueux avec le moteur fautif.
    - **Le fonctionnel ne fonctionne plus :** Il y a un autre problème avec le câblage.
    - **Le fonctionnel fonctionne :** Le moteur fautif est défectueux.

### La DEL d'alimentation est allumé, mais il ne communique pas.

1. Vérifier la connection à la carte de communication CAN du PLC.
    - **Correct :** Prochaine étape.
    - **Defectueux :** Pousser le connecteur DB9.

2. Vérifier que les fils sont bien connecté dans les borniers transportent les fils CAN.
    - **Oui :** Prochaine étape.
    - **Non :** Avec le disjoncteur désenclenché, vérifier la continuité de chaque fils.

3. Vérifier que le connecteur est bien enfoncé dans le moteur.
    - **Oui :** Prochaine étape.
    - **Non :** Avec le disjoncteur désenclenché, enlever et remettre le connecteur. Ensuite, enclencher le disjoncteur.

4. Dans la programmation du PLC, valider qu'ont utilise le bon ID pour chaque moteurs.
    - **Oui :** Prochaine étape.
    - **Non :** Changer pour le bon ID.

5. Utiliser le câble fournie par CubeMars pour connecter le moteur à une interface Web. Valider qu'il fonctionne.
    - **Tout est correct :** Valider à nouveau la chaine complète de communication.
    - **Ne peut pas se connecter :** Le moteur est peut-être défectueux.

