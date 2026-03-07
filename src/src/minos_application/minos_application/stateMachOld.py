class Robot:
    # State Constants
    START = "Start"
    ARRET_URGENCE = "Arret_Urgence"
    ATTENTE_COMMANDE = "Attente_Commande"
    AUTONOME = "Autonome"
    MANUEL = "Manuel"
    SUIVEUR = "Suiveur"
    STOP = "Stop"

    def __init__(self):
        self.current_state = self.START
        print("Prêt à commencer")

    def _transition(self, to_state):
        """Internal helper to handle state changes and callbacks."""
        source_id = self.current_state
        self.current_state = to_state
        
        # Construct the callback name (e.g., on_enter_Autonome)
        callback_name = f"on_enter_{to_state}"
        if hasattr(self, callback_name):
            # Mimic the 'source' object from the library
            source_mock = type('obj', (object,), {'id': source_id})
            getattr(self, callback_name)(source_mock)

    # --- Transitions ---
    
    def Auto(self):
        if self.current_state == self.START:
            self._transition(self.AUTONOME)
        else:
            print(f"{self.current_state} ne peut pas transitionner à AUTONOME")
            exit()

    def Joy(self):
        if self.current_state == self.START:
            self._transition(self.ATTENTE_COMMANDE)
        else:
            print(f"{self.current_state} ne peut pas transitionner à ATTENTE_COMMANDE")
            exit()

    def Follower(self):
        if self.current_state == self.START:
            self._transition(self.SUIVEUR)
        else:
            print(f"{self.current_state} ne peut pas transitionner à SUIVEUR")
            exit()

    def Joy_Auto(self):
        if self.current_state == self.ATTENTE_COMMANDE:
            self._transition(self.AUTONOME)
        else:
            print(f"{self.current_state} ne peut pas transitionner à AUTONOME")
            exit()

    def Joy_Man(self):
        if self.current_state == self.ATTENTE_COMMANDE:
            self._transition(self.MANUEL)
        else:
            print(f"{self.current_state} ne peut pas transitionner à MANUEL")
            exit()

    def Joy_Follower(self):
        if self.current_state == self.ATTENTE_COMMANDE:
            self._transition(self.SUIVEUR)
        else:
            print(f"{self.current_state} ne peut pas transitionner à SUIVEUR")
            exit()

    def Fin(self):
        if self.current_state == self.AUTONOME or self.current_state == self.MANUEL or self.current_state == self.SUIVEUR:
            self._transition(self.START)
        else:
            print(f"{self.current_state} ne peut pas transitionner à START")
            exit()

    def Urgence(self):
        # Can transition to Urgence from anywhere except Stop
        if self.current_state != self.STOP:
            self._transition(self.ARRET_URGENCE)
        else:
            print(f"{self.current_state} ne peut pas transitionner à ARRET_URGENCE")
            exit()

    def Fin_Urgence(self):
        if self.current_state == self.ARRET_URGENCE:
            self._transition(self.START)
        else:
            print(f"{self.current_state} ne peut pas transitionner à START par Fin_Urgence")
            exit()

    def Stopping(self):
        if self.current_state != self.STOP:
            self._transition(self.STOP)
        else:
            print(f"{self.current_state} ne peut pas transitionner à STOP")
            exit()

    # --- Callbacks (Logic) ---

    def on_enter_Attente_Commande(self, event):
        print("Attente de commande de mannette")

    def on_enter_Manuel(self, event):
        print("Manual Entered")

    def on_enter_Autonome(self, event):
        print("Autonome Entered")

    def on_enter_Suiveur(self, event):
        print("Suiveur Entered")

    def on_enter_Start(self, source):
        if source.id != "":
            print(f"Fin {source.id}")
        print("Prêt à commencer")

    def on_enter_Stop(self, source):
        print("Stopping robot")
            
    def on_enter_Arret_Urgence(self, source):
        if source.id == self.AUTONOME:
            print("Ajouter les réinitiations nav2 éventuellement")
        print("Ajouter les réinitiations générale éventuellement")


# -- Testing --
m = Robot()
m.Follower()
m.Fin()
m.Urgence()
m.Fin_Urgence()
m.Auto()
m.Urgence()
m.Fin_Urgence()
m.Joy()
m.Joy_Man()
m.Urgence()
m.Fin_Urgence()
m.Joy()
m.Joy_Auto()
m.Fin()
m.Stopping()