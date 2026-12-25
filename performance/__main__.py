"""python -m performance generer | interroger | rapport | exporter   (détails : --help)"""
import argparse, csv, sys
from pathlib import Path
from . import generateur as G
from .modele import HorsDomaine

AVIONS = Path(__file__).resolve().parent / 'avions'


def main(argv=None):
    a = argparse.ArgumentParser(prog='performance', description='Générateur de base de données de performances avion. ' + G.AVERTISSEMENT); s = a.add_subparsers(dest='cmd', required=True)
    p = s.add_parser('generer', help='calcule et enregistre toutes les tables'); p.add_argument('avion', help=f'fichier .toml, ou nom parmi : {", ".join(sorted(f.stem for f in AVIONS.glob("*.toml")))}'); p.add_argument('--base', default='performances.db'); p.add_argument('--processus', type=int)
    p = s.add_parser('interroger', help='valeur interpolée pour un cas'); p.add_argument('table', choices=G.CLES); p.add_argument('--base', default='performances.db'); p.add_argument('--generation', type=int); p.add_argument('--regime', choices=('max', 'economique'))
    for k, aide in (('masse', 'kg'), ('ecart_isa', '°C'), ('terrain_ft', 'ft'), ('vent_kt', 'kt, positif de face'), ('niveau', 'centaines de pieds')):
        p.add_argument('--' + k.replace('_', '-'), type=float, help=aide)
    p = s.add_parser('rapport', help='contrôles et comparaison avec la fiche publique'); p.add_argument('--base', default='performances.db')
    p = s.add_parser('exporter', help='un fichier CSV par table'); p.add_argument('dossier'); p.add_argument('--base', default='performances.db')
    o = a.parse_args(argv)
    try:
        if o.cmd == 'generer':
            f = Path(o.avion) if o.avion.endswith('.toml') else AVIONS / f'{o.avion}.toml'
            i, neuf = G.generer(f, o.base, o.processus); print(f'génération {i} ' + ('enregistrée' if neuf else 'déjà à jour : même code, mêmes données') + f' dans {o.base}'); return 0
        if not Path(o.base).exists():
            raise ValueError(f'{o.base} introuvable : lancer d’abord « generer »')
        con = G.ouvrir(o.base); g = con.execute('SELECT * FROM generation ORDER BY id DESC').fetchone()
        if o.cmd == 'interroger':
            r = G.interroger(con, o.table, o.generation, o.regime, **{k: getattr(o, k) for k in ('masse', 'ecart_isa', 'terrain_ft', 'vent_kt', 'niveau') if getattr(o, k) is not None})
            print('\n'.join(f'{k:14} {v:10.4g}' if abs(v) < 1000 else f'{k:14} {v:10.0f}' for k, v in r.items())); print(G.AVERTISSEMENT)
        elif o.cmd == 'rapport':
            print(f'{g["avion"]}, génération {g["id"]} du {g["cree_le"]}\n{g["avertissement"]}\n')
            for x in con.execute('SELECT * FROM controle WHERE generation = ?', (g['id'],)): print('OK  ' if x['reussi'] else 'NON ', f'{x["nom"]:32}', x['detail'])
            print()
            for x in con.execute('SELECT * FROM comparaison WHERE generation = ?', (g['id'],)): print(f'{x["groupe"]:14}{x["nom"]:32}{x["publie"]:8.6g} {x["unite"]:7}{x["modele"]:9.1f}{100 * x["ecart"]:7.1f} %')
        else:
            Path(o.dossier).mkdir(parents=True, exist_ok=True)
            for t in (*G.CLES, 'parametre', 'comparaison'):
                c = con.execute(f'SELECT * FROM {t} WHERE generation = ?', (g['id'],)); f = csv.writer(open(Path(o.dossier) / f'{t}.csv', 'w', newline='', encoding='utf-8')); f.writerow([x[0] for x in c.description]); f.writerows(tuple(x) for x in c)
            print(f'tables exportées dans {o.dossier}')
    except (ValueError, HorsDomaine, FileNotFoundError) as e:
        print('erreur :', e, file=sys.stderr); return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
