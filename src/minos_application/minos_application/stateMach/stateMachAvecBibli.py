from statemachine import StateMachine, State

class Robot(StateMachine):
    Start = State(initial= True)
    Arret_Urgence = State()
    Attente_Commande = State()
    Autonome = State()
    Manuel = State()
    Suiveur = State()
    Stop = State(final = True)

    Auto = Start.to(Autonome)
    Joy = Start.to(Attente_Commande)
    Follower = Start.to(Suiveur)

    def on_enter_Attente_Commande(self, event):
        print(f"Attente de commande de mannette")

    def on_enter_Manuel(self, event):
        print(f"Manual Entered")

    def on_enter_Autonome(self, event):
        print(f"Autonome Entered")

    def on_enter_Suiveur(self, event):
        print(f"Suiveur Entered")

    Joy_Auto = Attente_Commande.to(Autonome)
    Joy_Man = Attente_Commande.to(Manuel)
    Joy_Follower = Attente_Commande.to(Suiveur)

    Fin_Auto = Autonome.to(Start)
    Fin_Man = Manuel.to(Start)
    Fin_Suiveur = Suiveur.to(Start)

    def on_enter_Start(self, source):
        if(source.id != ""):
            print(f"Fin {source.id}")
        print(f"Prêt à commencer")
    
    Urgence = Start.to(Arret_Urgence) | Attente_Commande.to(Arret_Urgence) | Autonome.to(Arret_Urgence) | Manuel.to(Arret_Urgence) | Suiveur.to(Arret_Urgence)

    Stopping = Start.to(Stop) | Attente_Commande.to(Stop) | Autonome.to(Stop) | Manuel.to(Stop) | Suiveur.to(Stop)

    def on_enter_Stop(self, source):
        print(f"Stopping robot")
            
    def on_enter_Arret_Urgence(self, source):
        if(source.id == self.Autonome):
            print(f"Ajouter les réinitiations nav2 éventuellement")
        print(f"Ajouter les réinitiations générale éventuellement")

    Fin_Urgence = Arret_Urgence.to(Start)

#--Testing--
m = Robot()
m.Follower()
m.Fin_Suiveur()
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
m.Fin_Auto()
m.Stopping()
    