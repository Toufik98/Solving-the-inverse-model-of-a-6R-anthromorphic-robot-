# Modèle géométrique inverse d'un bras Stäubli RX90

[English version](README.md)

Une fonction MATLAB qui calcule les angles d'un bras à six axes à partir de la position et de l'orientation voulues pour l'outil.
Elle trouve jusqu'à huit solutions par la géométrie, puis en choisit une en les comparant aux angles actuels.

**Deux fonctions qu'elle appelle, `RX90data` et `TH`, manquent dans ce dépôt.** Elle ne peut pas fonctionner sans elles.

Travaux pratiques de robotique, Sorbonne Université, novembre 2020. Travail individuel : programme et rapport.
L'étude de cas permet de déplacer le bras et de voir les huit poses : [français](https://tferhat.com/me/fr/projets/bras-rx90) · [anglais](https://tferhat.com/me/en/projects/bras-rx90).

## Ce que fait le code

Tout est dans `Toufik_Ferhat_IK_RX90.m`.

1. Trouver le poignet, le point où se croisent les trois derniers axes.
2. Calculer les trois premiers angles, qui placent le poignet : deux choix pour l'épaule, deux pour le coude.
3. Calculer les trois derniers angles, qui orientent l'outil : deux choix pour le poignet. Cela fait huit.
4. Renvoyer la solution qui a le plus petit écart avec les angles actuels.

## Le lancer

Il faut MATLAB et les deux fonctions manquantes :

- `[L2, L3, L6, dh] = RX90data` : les longueurs du bras et la table de Denavit-Hartenberg, une ligne par axe.
- `TH(theta, ligne_dh)` : la matrice de transformation 4×4 d'un axe.

Ensuite, avec la pose utilisée dans le rapport (en mètres) :

```matlab
p   = [0.5; 0.4; 0.6];     % position de l'outil, en colonne
R   = diag([-1 -1 1]);     % orientation de l'outil
q_k = zeros(1, 6);         % angles actuels en radians, en ligne
q   = Toufik_Ferhat_IK_RX90(p, R, q_k)
```

MATLAB n'était pas disponible pour écrire ce README (janvier 2027). Cet exemple n'a pas été lancé, et les erreurs ci-dessous viennent d'une relecture du code.

## Erreurs connues

- Ligne 18 : le contrôle de portée dit toujours oui. MATLAB lit `a < d < b` comme `(a < d) < b`.
- Ligne 18 : il mesure aussi le mauvais point. C'est le poignet qui doit être à portée, pas l'outil. Avec `w = norm(p4)`, le bon test est `abs(L2 - L3) <= w && w <= L2 + L3`.
- Ligne 56 : quand le poignet est hors de portée, le code prend donc la racine carrée d'un nombre négatif.
- Ligne 128 : −180° et 180° sont traités comme éloignés, alors que c'est le même angle. La solution choisie n'est pas toujours la plus proche.
- Ligne 128 : `q_k` doit être en ligne, mais la fonction renvoie une colonne (ligne 141). Transposez le résultat avant de le redonner en entrée.

Les butées des axes et les obstacles ne sont pas pris en compte.
