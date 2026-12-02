# Modifier ce wiki

[Projet](Home) · [Mécanique](Mecanique) · [Électrique](Electrique) · [Logiciel](Logiciel)

[Accueil Logiciel](Logiciel) · [Packages](Packages) · [Dépannage](Depannage) · [Index logiciel](Index)

Le wiki est un dépôt Git séparé du code. Les petites modifications peuvent se faire dans l’interface GitHub (bouton **Edit**); pour plusieurs pages, travailler en local.

## Organisation

- Une page = un fichier `.md` à la racine; le nom du fichier donne l’URL. Les liens internes n’ont pas d’extension : `[Navigation](Navigation)`.
- `Home.md` : accueil du projet; `Logiciel.md` : accueil logiciel; `_Sidebar.md` : menu latéral; `_Footer.md` : pied de page.
- Images et fichiers : dossiers `images/` et `fichiers/`.
- Chaque page logicielle commence par les deux lignes de navigation (Projet / Logiciel).

## Modifier en local

```bash
git clone https://github.com/Boie0601/MinosUdeS.wiki.git
cd MinosUdeS.wiki
# modifier les pages
git status
git diff
git add -A
git commit -m "Wiki : mise à jour de la page Navigation"
git push
```

Le push publie immédiatement. Ne pas forcer un push (`--force`).

## Après une modification

Vérifier dans GitHub le rendu de la page, de la sidebar, des tableaux et des diagrammes Mermaid. Ajouter toute nouvelle page à `_Sidebar.md` et à [Index](Index). Garder la documentation alignée sur le code : [Développement](Developpement).

Sources : [modifier un wiki](https://docs.github.com/fr/communities/documenting-your-project-with-wikis/adding-or-editing-wiki-pages), [sidebar et footer](https://docs.github.com/fr/communities/documenting-your-project-with-wikis/creating-a-footer-or-sidebar-for-your-wiki).
