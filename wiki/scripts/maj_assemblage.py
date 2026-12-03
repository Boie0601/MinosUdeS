"""Synchronise wiki/Assemblage.md avec le cahier d'assemblage.

Source : Hardware/Mécanique/Guide d'assemblage/CAHIER D'ASSY.pdf
Une sous-section par page du PDF : image de la page + lien vers le PDF.
Relancer après chaque mise à jour du cahier, depuis n'importe quel dossier :

    python wiki/scripts/maj_assemblage.py      (prérequis : pip install pymupdf)

Ce que fait le script :
- exporte chaque page en wiki/images/assy/page-NN.png (supprime les anciennes pages en trop);
- réécrit la zone entre les marqueurs ASSY:DEBUT et ASSY:FIN de wiki/Assemblage.md.
Le PDF n'est pas copié : la page pointe vers celui de Hardware/Mécanique (lien GitHub),
qui s'ouvre directement dans le navigateur.

Conservé d'une mise à jour à l'autre (associé au numéro de page) : le titre de chaque
sous-section (« ### 7.N Titre »). Le PDF exporté d'Onshape n'a pas de texte lisible, donc
une nouvelle page s'appelle « Page N » jusqu'à ce qu'on la renomme.
Tout le reste de la zone est régénéré.
"""

from __future__ import annotations

import re
import sys
from pathlib import Path
from urllib.parse import quote

import pymupdf  # pip install pymupdf

WIKI = Path(__file__).resolve().parent.parent
DEPOT = WIKI.parent
PDF_SOURCE = DEPOT / "Hardware" / "Mécanique" / "Guide d'assemblage" / "CAHIER D'ASSY.pdf"
PDF_URL = "https://github.com/MinosUdeS/MinosUdeS/blob/main/" + quote(
    PDF_SOURCE.relative_to(DEPOT).as_posix(), safe="/"
)
DOSSIER_IMAGES = WIKI / "images" / "assy"
PAGE_MD = WIKI / "Assemblage.md"
NUMERO_SECTION = "7"
DPI = 110

DEBUT = "<!-- ASSY:DEBUT (zone générée par wiki/scripts/maj_assemblage.py, ne modifier à la main que les titres) -->"
RE_DEBUT = re.compile(r"<!-- ASSY:DEBUT[^\n]*?-->")
FIN = "<!-- ASSY:FIN -->"


def titre_page(doc: pymupdf.Document, index: int, titres: dict[int, str]) -> str:
    """Titre déjà écrit dans le .md, sinon signet du PDF, sinon « Page N »."""
    if titres.get(index + 1):
        return titres[index + 1]
    for _niveau, titre, page in doc.get_toc():
        if page == index + 1 and titre.strip():
            return titre.strip()
    return f"Page {index + 1}"


def main() -> int:
    if not PDF_SOURCE.exists():
        print(f"PDF introuvable : {PDF_SOURCE}", file=sys.stderr)
        return 1

    brut = PAGE_MD.read_bytes().decode("utf-8")
    fin_ligne = "\r\n" if "\r\n" in brut else "\n"
    texte = brut.replace("\r\n", "\n")
    m = RE_DEBUT.search(texte)
    if not m or FIN not in texte[m.end():]:
        print("Marqueurs ASSY:DEBUT / ASSY:FIN absents de Assemblage.md", file=sys.stderr)
        return 1
    avant, reste = texte[: m.start()], texte[m.end():]
    zone, apres = reste.split(FIN, 1)
    re_titre = re.compile(rf"^### {NUMERO_SECTION}\.(\d+) (.+)$", re.MULTILINE)
    titres = {int(n): t.strip() for n, t in re_titre.findall(zone)}

    doc = pymupdf.open(PDF_SOURCE)
    DOSSIER_IMAGES.mkdir(parents=True, exist_ok=True)
    attendues = set()
    for i, page in enumerate(doc):
        nom = f"page-{i + 1:02d}.png"
        attendues.add(nom)
        page.get_pixmap(dpi=DPI).save(DOSSIER_IMAGES / nom)
    for vieux in DOSSIER_IMAGES.glob("page-*.png"):
        if vieux.name not in attendues:
            vieux.unlink()

    blocs = [
        "",
        f"Cahier d'assemblage complet : [CAHIER D'ASSY.pdf]({PDF_URL}) ({doc.page_count} pages).",
        "",
    ]
    sommaire = []
    for i in range(doc.page_count):
        n = i + 1
        titre = titre_page(doc, i, titres)
        entete = f"{NUMERO_SECTION}.{n} {titre}"
        ancre = re.sub(r"[^\w\- ]", "", entete.lower()).replace(" ", "-")
        sommaire.append(f"{n}. [{entete}](#{ancre})")
        blocs += [
            "---",
            "",
            f"### {entete}",
            "",
            f"[![{titre}](images/assy/page-{n:02d}.png)](images/assy/page-{n:02d}.png)",
            "",
            f"*Page {n} du [cahier d'assemblage]({PDF_URL}). Clique sur l'image pour l'agrandir.*",
            "",
        ]

    zone_neuve = "\n".join(["", "", "**Ordre d'assemblage**", "", *sommaire, *blocs])
    resultat = avant + DEBUT + zone_neuve + "\n" + FIN + apres
    PAGE_MD.write_bytes(resultat.replace("\n", fin_ligne).encode("utf-8"))
    print(f"{doc.page_count} pages -> wiki/Assemblage.md, wiki/images/assy/")
    return 0


if __name__ == "__main__":
    sys.exit(main())
