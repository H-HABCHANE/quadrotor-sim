"""Générateur de performances : physique, calage, base, contrôles, interpolation, commande."""
import copy, math, sqlite3, sys
from pathlib import Path
import numpy as np, pytest
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from performance import calage, generateur as G, precision
from performance.__main__ import main
from performance.modele import FT, KT, NM, Avion, HorsDomaine, atmosphere, cas_vers_tas, tas_vers_cas

AV = Path(__file__).resolve().parents[1] / 'performance' / 'avions'
D = G.lire(AV / 'atr72_600.toml'); A = Avion(donnees=D)


@pytest.fixture(scope='module')
def petite():
    d = copy.deepcopy(D); d['grille'] = dict(masse=[18000, 20000, 22800], ecart_isa=[0, 15, 30], niveau=[0, 100, 200, 250], terrain_ft=[0, 3000, 6000], vent_kt=[-10, 0, 20]); return d


@pytest.fixture(scope='module')
def base(petite, tmp_path_factory):
    f = tmp_path_factory.mktemp('b'); t = f / 'a.toml'
    s = (AV / 'atr72_600.toml').read_text(); s = s[:s.index('[grille]')] + '[grille]\n' + '\n'.join(f'{k} = {v}' for k, v in petite['grille'].items())
    t.write_text(s); assert G.generer(t, f / 'p.db', 1) == (1, True)
    return f / 'p.db', t


def test_atmosphere_standard():
    p, t, r = atmosphere(5000)                                     # table ISA : 54 020 Pa, 255,65 K, 0,7361 kg/m3
    assert p == pytest.approx(54020, rel=1e-4) and t == pytest.approx(255.65) and r == pytest.approx(0.73612, rel=1e-4)
    with pytest.raises(ValueError):
        atmosphere(15000)


def test_vitesse_corrigee_aller_retour_et_valeur_connue():
    assert cas_vers_tas(200 * KT, 0) == pytest.approx(200 * KT, rel=1e-6)
    assert cas_vers_tas(250 * KT, 10000 * FT) / KT == pytest.approx(288.70, abs=.02)          # recalculé à part avec la pression et la vitesse du son de la table ISA
    for c in (90, 170, 250):
        assert tas_vers_cas(cas_vers_tas(c * KT, 6000, 12), 6000, 12) == pytest.approx(c * KT, rel=1e-9)


def test_helice_disque_actif():
    for v in (0.0, 50.0, 140.0):
        t = A.poussee(1.5e6, v, 1.0); vi = (-v + math.sqrt(v * v + 2 * t / A.disque)) / 2
        assert t * (v + vi) == pytest.approx(1.5e6 * A.rendement_helice, rel=1e-9)       # bilan d'énergie
        assert A.puissance_pour(t, v, 1.0) == pytest.approx(1.5e6, rel=1e-9)


def test_croisiere_max_est_un_equilibre():
    v, q, lim = A.croisiere_max(21000, 6000); rho = atmosphere(6000)[2]
    assert lim == 'puissance' and 2 * A.poussee(A.puissance('croisiere', 6000), v, rho) == pytest.approx(A.trainee(21000, v, rho), rel=1e-6)


def test_montee_bilan_d_energie():
    """Énergie gagnée = travail (poussée - traînée), en comptant l'accélération à vitesse corrigée constante."""
    h, m = 3000.0, 21000; vz, v, _ = A.montee(m, h); rho = atmosphere(h)[2]; dv = (cas_vers_tas(170 * KT, h + 1) - cas_vers_tas(170 * KT, h - 1)) / 2
    ex = (2 * A.poussee(A.puissance('montee', h), v, rho) - A.trainee(m, v, rho)) * v
    assert m * G_ * vz + m * v * dv * vz == pytest.approx(ex, rel=1e-3)


G_ = 9.80665


def test_consommation_a_puissance_nulle_et_droite():
    assert A.debit(0, 0) > 0 and A.debit(0, 6000) < A.debit(0, 0)
    assert A.debit(2e6, 0) - A.debit(1e6, 0) == pytest.approx(A.cs * 1e6 / 3.6e6)


def test_mission_masses_coherentes():
    x = A.mission(300 * NM); y = A.mission(300 * NM, passagers=40)
    assert x['masse_decollage'] == pytest.approx(A.masse_a_vide + 72 * 95 + x['carburant_embarque'], abs=60)
    assert y['carburant_bloc'] < x['carburant_bloc'] and A.rayon(40) > A.rayon(72)


def test_calage_enregistre_dans_le_fichier():
    x, e = calage.caler(D); assert max(map(abs, e)) < 1e-3
    for n, v in x.items():
        assert D['parametres'][n][0] == pytest.approx(v, rel=2e-3) and D['parametres'][n][2] == 'cale'


def test_points_publies_absents_du_reglage():
    """19 valeurs publiées sur 21 à moins de 5 % ; les deux autres sont connues et documentées."""
    l = [x for x in calage.tableau(A) if x[0] == 'verification'] + calage.seconde_fiche(Avion(AV / 'atr72_600_xt.toml'))
    assert len(l) == 21 and {(x[0], x[1]) for x in l if abs(x[5]) > .05} == {('verification', 'debit_croisiere_max'), ('seconde_fiche', 'rayon_max_passagers')}
    assert max(abs(x[5]) for x in l) < .16


def test_base_complete_et_tracable(base):
    c = G.ouvrir(base[0])
    assert [c.execute(f'SELECT COUNT(*) FROM {t}').fetchone()[0] for t in ('decollage', 'montee', 'croisiere')] == [81, 36, 72]
    assert c.execute('SELECT COUNT(*) FROM parametre').fetchone()[0] == len(D['parametres']) and c.execute('SELECT MIN(reussi) FROM controle').fetchone()[0] == 1
    assert c.execute('SELECT COUNT(*) FROM decollage WHERE raison IS NOT NULL').fetchone()[0] > 0                  # points impossibles gardés


def test_regenerer_ne_recalcule_pas_et_un_changement_cree_une_generation(base, tmp_path):
    b, t = base; assert G.generer(t, b, 1) == (1, False)
    t2 = tmp_path / 'x.toml'; t2.write_text(t.read_text().replace('oswald = [0.85', 'oswald = [0.84'))
    copie = tmp_path / 'c.db'; copie.write_bytes(b.read_bytes()); assert G.generer(t2, copie, 1) == (2, True)


def test_parallele_identique_au_sequentiel(petite):
    assert G.calculer(petite, 1) == G.calculer(petite, 3)


@pytest.mark.parametrize('table,champ,facteur,controle', [('decollage', 'longueur_m', .5, 'decollage_selon_masse'), ('montee', 'vz_ft_min', 3, 'montee_selon_masse'),
                                                         ('croisiere', 'cas_kt', 3, 'vitesse_limite_respectee'), ('montee', 'temps_min', float('nan'), 'montee_valeurs_finies')])
def test_une_valeur_fausse_est_refusee(petite, table, champ, facteur, controle):
    t = G.calculer(petite, 1); l = [x for x in t[table] if x['raison'] is None and x['masse'] == 22800][-1]; l[champ] *= facteur
    assert not G.controler(petite, t)[controle][0]


def test_une_ligne_manquante_est_refusee(petite):
    t = G.calculer(petite, 1); t['montee'].pop(); assert not G.controler(petite, t)['montee_complet'][0]


def test_echec_de_controle_n_ecrit_rien(base, tmp_path, monkeypatch):
    monkeypatch.setattr(G, 'controler', lambda d, t: {'x': (False, 'essai')})
    with pytest.raises(ValueError, match='refusée'):
        G.generer(base[1], tmp_path / 'n.db', 1)
    assert sqlite3.connect(tmp_path / 'n.db').execute('SELECT COUNT(*) FROM decollage').fetchone()[0] == 0


def test_interpolation(base, petite):
    c = G.ouvrir(base[0]); q = dict(masse=20000, ecart_isa=0, terrain_ft=3000, vent_kt=0)
    assert G.interroger(c, 'decollage', **q)['longueur_m'] == pytest.approx(G.point_decollage(A, *q.values())['longueur_m'], rel=1e-12)       # exact sur la grille
    a, b, m = (G.interroger(c, 'montee', masse=x, ecart_isa=0, niveau=100)['temps_min'] for x in (18000, 20000, 19500)); assert m == pytest.approx(.25 * a + .75 * b)
    with pytest.raises(ValueError, match='hors de la base'):
        G.interroger(c, 'montee', masse=25000, ecart_isa=0, niveau=100)
    with pytest.raises(HorsDomaine):
        G.interroger(c, 'decollage', masse=22500, ecart_isa=29, terrain_ft=5900, vent_kt=0)


def test_erreur_d_interpolation_bornee(tmp_path):
    b = tmp_path / 'p.db'; G.generer(AV / 'atr72_600.toml', b); r = precision.mesurer(b, AV / 'atr72_600.toml', 80)
    assert r['decollage']['longueur_m']['p95'] < .02 and r['croisiere_max']['debit_kg_h']['p95'] < .02 and r['montee']['temps_min']['p95'] < .05
    assert all(x['reponses_a_tort'] == 0 for x in r.values())


def test_commande(base, tmp_path, capsys):
    b = str(base[0])
    assert main(['interroger', 'decollage', '--masse', '20000', '--ecart-isa', '0', '--terrain-ft', '0', '--vent-kt', '0', '--base', b]) == 0 and 'Interdit en exploitation' in capsys.readouterr().out
    assert main(['interroger', 'montee', '--masse', '20000', '--base', b]) == 1 and 'il faut exactement' in capsys.readouterr().err
    assert main(['rapport', '--base', str(tmp_path / 'absente.db')]) == 1 and not (tmp_path / 'absente.db').exists()
    assert main(['exporter', str(tmp_path / 'csv'), '--base', b]) == 0 and len((tmp_path / 'csv' / 'montee.csv').read_text().splitlines()) == 37


def test_fichier_avion_mal_ecrit(tmp_path):
    f = tmp_path / 'a.toml'; f.write_text((AV / 'atr72_600.toml').read_text().replace('"hypothese"]', '"certifie"]', 1))
    with pytest.raises(ValueError, match='origine'):
        G.lire(f)
