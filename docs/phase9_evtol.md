# Prédimensionnement d'un eVTOL à voilure fixe

À partir de quelle distance une aile devient-elle rentable sur un petit drone de livraison ? Le programme prend une mission (charge, distance, durée en stationnaire) et dimensionne un drone à quatre rotors de sustentation, une hélice de croisière et une aile.

![Masse, charges et sensibilités](../results/evtol.png)

```bash
pip install -r requirements-mdo.txt
python dimensionner_evtol.py --charge 0.5 --distance 30 --stationnaire 90
python dimensionner_evtol.py --etude       # environ 20 s -> results/evtol.json et evtol.png
python -m pytest -q tests/test_evtol.py
```

## Modèle

| Discipline | Méthode |
|---|---|
| Aérodynamique | Ligne portante de Prandtl (série de Glauert) ou réseau de tourbillons (VLM) écrit pour ce projet ; traînée de frottement par plaque plane turbulente |
| Charges | Facteur de manoeuvre de 3,8 ou rafale de 7,5 m/s avec atténuation de Pratt |
| Structure | Longeron en carbone calculé sur le moment de flexion, coefficient 1,5 |
| Propulsion | Disque actif en vol vertical, rendement constant en croisière |
| Énergie | Stationnaire, croisière, 15 % de réserve, puissance massique maximale |
| Masse et centrage | Bilan de masse, point neutre aile + empennage par VLM, position de la batterie |

OpenMDAO minimise la masse au décollage en choisissant la surface d'aile, l'allongement et la vitesse. Contraintes : croisière à au moins 1,3 fois la vitesse de décrochage et nombre de Reynolds d'au moins 150 000.

## Validation

| Contrôle | Calcul | Référence | Écart |
|---|---:|---:|---:|
| Aile Warren-12, pente de portance (1/rad) | 2,749 | 2,743 | 0,2 % |
| Aile Warren-12, pente du moment (1/rad) | -3,096 | -3,10 | 0,1 % |
| Aile elliptique, ligne portante | | solution exacte de Prandtl | < 1e-9 |

Référence : W. H. Mason, *Applied Computational Aerodynamics*, chapitre 6, [figure 6-33](https://archive.aoe.vt.edu/mason/Mason_f/CAtxtChap6.pdf), Virginia Tech. Ce sont des valeurs de calcul publiées, pas des essais en soufflerie. Seule l'aile est validée ainsi, pas le drone complet.

Le résultat d'OpenMDAO (1,761 kg) est confirmé par une recherche sur grille sans OpenMDAO, qui trouve au mieux 1,791 kg.

## Résultats pour 0,5 kg sur 30 km

| Masse | Envergure | Croisière | Finesse | Puissance en stationnaire | en croisière |
|---:|---:|---:|---:|---:|---:|
| 1,76 kg | 1,00 m | 16,8 m/s | 8,5 | 243 W | 67 W |

- **L'aile devient rentable vers 8 km.** En dessous, le multirotor est plus léger. À 20 km il pèse 2,54 kg contre 1,62 kg. À 40 km, il ne converge plus sous 100 kg.
- **La ligne portante suffit ici.** Avec le VLM, la masse optimale change de 0,1 %, alors que la pente de portance diffère de 5 %.
- **Jusqu'à 10 km, la batterie est imposée par la puissance** du vol vertical, pas par l'énergie : la masse reste à 1,50 kg.
- **Le premier centrage était mauvais.** Avec la soute à 0,45 m du nez, le drone chargé avait 15 % de marge statique, mais -2,7 % après la livraison, donc instable. La soute est maintenant au centre de gravité. Un décalage de 2 cm vers l'arrière ramène la marge à 10,7 %.
- **Une rafale de 7,5 m/s en croisière ferait décrocher l'aile.** À 16,8 m/s, l'aile décroche dès un facteur de charge de 1,7, alors que cette rafale en demanderait 3,2. La structure, calculée à 3,8, a donc de la marge, mais il faudrait voler plus vite par vent fort.
- **L'énergie massique de la batterie pèse le plus :** 20 % de moins alourdit le drone de 7,3 %.

## Limites

- Les masses, rendements et traînées parasites sont des hypothèses, sans mesure ni données constructeur.
- Le multirotor de comparaison consomme en avançant autant qu'en stationnaire, à 15 m/s. Le seuil de 8 km dépend de ce choix.
- Profils minces et écoulement attaché. Le décrochage est un coefficient fixe (1,3). Le fuselage, déstabilisant, est absent du point neutre.
- La transition entre vol vertical et croisière est seulement comptée dans la durée de stationnaire. Ni aéroélasticité, ni latéral, ni interaction entre rotors et aile.
- L'optimum touche les deux contraintes (décrochage et Reynolds) : elles fixent en grande partie la taille de l'aile.
