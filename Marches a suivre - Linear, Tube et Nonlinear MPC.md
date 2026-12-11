# Marches à suivre – concevoir un Linear MPC, un Tube MPC et un Nonlinear MPC

Complément au glossaire `Glossaire - Sets et variantes de MPC.md`. Pour chaque MPC : ce qu'on calcule **hors ligne** (une seule fois), ce qu'on résout **en ligne** (à chaque pas) et ce qu'il faut vérifier.
Notations : $x^+ = Ax+Bu$ (ou $f(x,u)$), contraintes $\mathcal X=\{x\mid H_xx\le k_x\}$, $\mathcal U=\{u\mid H_uu\le k_u\}$, horizon $N$.
Le numéro entre crochets renvoie au cours : [L5] = cours 05, etc.

---

## 1. Linear MPC (avec terminal cost et terminal set) [L5], [L6]

### Hors ligne

1. **Modèle.** Obtenir $(A,B)$ en temps discret : discrétiser le modèle continu (exact/ZOH) et linéariser autour du point de fonctionnement si nécessaire. Vérifier que $(A,B)$ est stabilisable.
2. **Contraintes.** Écrire $\mathcal X$ et $\mathcal U$ sous forme de polytopes $H_xx\le k_x$ et $H_uu\le k_u$.
3. **Poids.** Choisir $Q\succeq0$ et $R\succ0$ (stage cost $l(x,u)=x^TQx+u^TRu$), puis l'horizon $N$.
4. **Terminal controller et terminal cost (LQR).** Résoudre la DARE
   $$P = Q + A^TPA - A^TPB(R+B^TPB)^{-1}B^TPA,\qquad K = -(R+B^TPB)^{-1}B^TPA$$
   puis poser $V_f(x)=x^TPx$ et $\kappa_f(x)=Kx$.

5. **Terminal set.** Calculer le maximal invariant set de $x^+=(A+BK)x$ sous les contraintes $\{x\in\mathcal X,\ Kx\in\mathcal U\}$ :
   $$\Omega_0=\{x\mid H_xx\le k_x,\ H_uKx\le k_u\},\qquad \Omega_{i+1}=\mathrm{pre}(\Omega_i)\cap\Omega_i$$
   avec $\mathrm{pre}(\Omega)=\{x\mid F(A+BK)x\le f\}$ pour $\Omega=\{x\mid Fx\le f\}$. On s'arrête quand $\Omega_{i+1}=\Omega_i$, et on pose $\mathcal X_f=\Omega_i$.
6. **Vérifier les 3 hypothèses de stabilité :**
   - $l$ est défini positif ;
   - $\mathcal X_f$ est invariant sous $\kappa_f$, avec $\mathcal X_f\subseteq\mathcal X$ et $K\mathcal X_f\subseteq\mathcal U$ ;
   - $V_f(x^+)-V_f(x)\le-l(x,\kappa_f(x))$, ce qui est automatique avec le choix LQR.
7. **Mettre sous forme de QP.** Les variables sont $(x_1,\dots,x_N,u_0,\dots,u_{N-1})$ : formulation creuse avec contraintes d'égalité. On peut aussi éliminer les états avec $x_i=A^ix_0+\sum_k A^{i-1-k}Bu_k$ : formulation condensée, plus dense.

### En ligne (à chaque pas $k$)

8. Mesurer ou estimer l'état $x(k)$.
9. Résoudre le QP
   $$\min_{u}\ \sum_{i=0}^{N-1}\big(x_i^TQx_i+u_i^TRu_i\big)+x_N^TPx_N\quad\text{s.t.}\quad x_0=x(k),\ x_{i+1}=Ax_i+Bu_i,\ x_i\in\mathcal X,\ u_i\in\mathcal U,\ x_N\in\mathcal X_f$$
10. Appliquer **uniquement** $u_0^\star$, puis recommencer au pas suivant (receding horizon).

### Garanties et réglages

- **Résultat :** faisabilité récursive et stabilité asymptotique sur le feasible set $\mathcal X_N$.
- **Feasible set trop petit :** augmenter $N$, ou retirer $\mathcal X_f$ et vérifier la stabilité par simulation (MPC sans terminal set).
- **Contraintes d'état parfois infaisables :** passer aux **soft constraints**. On ajoute des slacks $\epsilon_i\ge0$ et la pénalité $\epsilon^TS\epsilon+s\lVert\epsilon\rVert_1$, en gardant les contraintes d'**entrée** dures.
- **Suivre une référence $r$ (tracking) :**
  - calculer la cible en résolvant
    $$\begin{bmatrix}I-A & -B\\ C & 0\end{bmatrix}\begin{bmatrix}x_s\\u_s\end{bmatrix}=\begin{bmatrix}0\\r\end{bmatrix}$$
    sous contraintes ;
  - résoudre le même QP en variables $\Delta x=x-x_s$ et $\Delta u=u-u_s$, avec les contraintes décalées $H_x\Delta x\le k_x-H_xx_s$ et $H_u\Delta u\le k_u-H_uu_s$ ;
  - appliquer $u=u_s+\Delta u_0^\star$.
- **Perturbation constante inconnue (offset-free) :**
  - augmenter le modèle avec $d^+=d$, $B_d$, $C_d$ ($n_d=n_y$). Le modèle augmenté doit être observable, c'est-à-dire $\operatorname{rank}\begin{bmatrix}A-I & B_d\\ C & C_d\end{bmatrix}=n_x+n_d$ ;
  - concevoir un observateur $L=[L_x;L_d]$ qui rend l'erreur d'estimation stable ;
  - à chaque pas, estimer $(\hat x,\hat d)$, recalculer la cible avec $\hat d$ :
    $$x_s=Ax_s+Bu_s+B_d\hat d,\qquad Cx_s+C_d\hat d=r$$
  - puis résoudre le tracking MPC.

---

## 2. Tube MPC (système linéaire, bruit additif borné) [L7b]

Système : $x^+=Ax+Bu+w$, avec $w\in\mathcal W$ borné et **connu**.

### Hors ligne

1. **Modèle et bruit.** $(A,B)$, contraintes $\mathcal X$ et $\mathcal U$, et l'ensemble $\mathcal W$ (polytope, par exemple une boîte).
2. **Gain du tube $K$.** Choisir $K$ tel que $A+BK$ soit stable (Schur), typiquement le LQR. Il servira à corriger l'écart entre l'état réel et l'état nominal.
3. **Section du tube : mRPI $\mathcal E$.** Pour l'erreur $e^+=(A+BK)e+w$ :
   $$\Omega_0=\{0\},\qquad \Omega_{i+1}=\Omega_i\oplus (A+BK)^i\,\mathcal W$$
   On s'arrête quand $\Omega_{i+1}=\Omega_i$ (ou après un $i$ grand, en approximation), et on pose $\mathcal E=\Omega_i$.
4. **Resserrer les contraintes d'état :**
   $$\tilde{\mathcal X}=\mathcal X\ominus\mathcal E=\{z\mid H_xz\le k_x-h_{\mathcal E}(H_x)\},\qquad h_{\mathcal E}(H_x)=\max_{e\in\mathcal E}H_xe\ \text{(ligne par ligne)}$$
5. **Resserrer les contraintes d'entrée :** $\tilde{\mathcal U}=\mathcal U\ominus K\mathcal E$, avec $k_u-\max_{e\in\mathcal E}H_uKe$.
   - Il faut que $\tilde{\mathcal X}$ et $\tilde{\mathcal U}$ soient **non vides**.
   - Si ce n'est pas le cas, $\mathcal W$ est trop grand ou $K$ est mal choisi.
6. **Terminal cost.** Poser $V_f(z)=z^TPz$, avec $P$ issu de la DARE pour $(A,B,Q,R)$.
7. **Terminal set.** Prendre le maximal invariant set de $z^+=(A+BK)z$ dans les contraintes **resserrées** : $\mathcal X_f\subseteq\tilde{\mathcal X}$ et $K\mathcal X_f\subseteq\tilde{\mathcal U}$. C'est le même algorithme qu'au point 5 du Linear MPC, appliqué à $\tilde{\mathcal X}$ et $\tilde{\mathcal U}$.

### En ligne (à chaque pas)

8. Mesurer $x(k)$.
9. Résoudre le QP sur la trajectoire **nominale** $(z,v)$. Le premier centre du tube $z_0$ est une **variable** :
   $$\min_{z,v}\ \sum_{i=0}^{N-1}\big(z_i^TQz_i+v_i^TRv_i\big)+z_N^TPz_N$$
   $$\text{s.t.}\quad z_{i+1}=Az_i+Bv_i,\quad z_i\in\tilde{\mathcal X},\quad v_i\in\tilde{\mathcal U},\quad z_N\in\mathcal X_f,\quad x(k)\in z_0\oplus\mathcal E\ \ (\Leftrightarrow\ x(k)-z_0\in\mathcal E)$$
10. Appliquer la loi du tube :
    $$u = K\big(x(k)-z_0^\star\big)+v_0^\star$$

### Garanties et points d'attention

- **Résultat :** les contraintes sont respectées pour **toute** perturbation $w\in\mathcal W$ (invariance robuste), et l'état converge vers l'**ensemble** $\mathcal E$, pas vers 0.
- **Conservatisme :** plus $\mathcal W$ est grand, plus $\mathcal E$ est grand et plus le feasible set rétrécit. Un $K$ plus agressif réduit $\mathcal E$ mais consomme davantage de l'entrée ($K\mathcal E$ grandit). C'est le compromis principal.
- **Prérequis :** il faut connaître $\mathcal W$. Sans lui, faire un MPC nominal (ISS, sans garantie sur les contraintes).

---

## 3. Nonlinear MPC (NMPC) [L5], [L8]

Système : $\dot x=f_c(x,u)$, ou directement $x^+=f(x,u)$, avec contraintes $g(x,u)\le0$.

### Hors ligne

1. **Modèle.** Écrire $f_c(x,u)$ (physique du système), puis choisir la période d'échantillonnage $h$.
2. **Discrétisation.** Deux options :
   - **intégration explicite (RK4)**, simple et indépendante de l'optimiseur :
     $$x^+=\hat f(x,u)=x+\tfrac h6(k_1+2k_2+2k_3+k_4),\quad k_1=f_c(x,u),\ k_2=f_c(x+\tfrac h2k_1,u),\ k_3=f_c(x+\tfrac h2k_2,u),\ k_4=f_c(x+hk_3,u)$$
   - **collocation** : des points $\theta_{k,j}$ deviennent des variables, et la dynamique devient des contraintes du NLP. C'est plus précis, au prix d'un problème plus gros.
3. **Coût et contraintes.** Choisir le stage cost $l(x,u)$ (souvent quadratique autour de la cible), $N$, et les contraintes $g(x,u)\le0$.
4. **Terminal ingredients (pour les garanties).**
   - Linéariser en l'équilibre : $A=\partial f/\partial x$, $B=\partial f/\partial u$.
   - En déduire le LQR $(P,K)$, puis poser $V_f(x)=x^TPx$ (souvent avec un facteur de sécurité) et $\mathcal X_f=\{x\mid x^TPx\le\alpha\}$, avec $\alpha$ assez petit pour que :
     - $\mathcal X_f$ soit invariant sous $\kappa_f(x)=Kx$ pour le système **non linéaire** ;
     - les contraintes soient respectées dans $\mathcal X_f$ ;
     - $V_f$ décroisse d'au moins $l$.
   - Ces trois conditions sont les mêmes qu'en linéaire, mais elles sont difficiles à calculer. En pratique, on prend souvent un $N$ long sans $\mathcal X_f$ et on vérifie par simulation.
5. **Transcription en NLP.**
   - **Single shooting :** seules les entrées sont des variables, les états viennent de la simulation $x_{k+1}=\hat f(x_k,u_k)$. C'est un petit problème, mais à éviter pour un système instable ou un horizon long.
   - **Multiple shooting** (à privilégier) : les variables sont $(x_0,\dots,x_N,u_0,\dots,u_{N-1})$, avec les contraintes de continuité $x_{k+1}=\hat f(x_k,u_k)$. Le problème est plus gros mais creux, et plus robuste.
   - **Collocation :** comme le multiple shooting, avec en plus les points de collocation.
6. **Dérivées.** Obtenir les gradients et jacobiennes par **différentiation automatique** (AD, forward mode), avec un outil comme scaly, CasADi ou JAX. Ne pas les dériver à la main.
7. **Solveur.** SQP (un QP par itération, Hessien de Gauss-Newton si le coût est de type moindres carrés) ou méthode de points intérieurs pour NLP.

### En ligne (à chaque pas)

8. Mesurer ou estimer $x(k)$.
9. **Initialisation à chaud (warm start).** Reprendre la solution précédente décalée d'un pas, $(u_1^\star,\dots,u_{N-1}^\star,\ \kappa_f(x_N^\star))$, et faire de même pour les états. C'est crucial, car le NLP est non convexe : un mauvais point de départ donne un mauvais optimum local, ou une résolution lente.
10. Résoudre le NLP
    $$\min_{x,u}\ \sum_{i=0}^{N-1}l(x_i,u_i)+V_f(x_N)\quad\text{s.t.}\quad x_0=x(k),\ x_{i+1}=\hat f(x_i,u_i),\ g(x_i,u_i)\le0,\ x_N\in\mathcal X_f$$
11. Appliquer $u_0^\star$ et recommencer.

### Points d'attention

- **Garanties :** la théorie de stabilité est la même qu'en linéaire si les trois hypothèses sur $(\mathcal X_f, V_f, \kappa_f)$ sont vérifiées. En revanche, le solveur ne trouve qu'un **optimum local**, et le temps de calcul n'est pas borné.
- **Temps réel :** limiter le nombre d'itérations de SQP (par exemple une seule itération par pas, avec warm start), ou réduire $N$ et le nombre de variables.
- **Réglage :** $Q$, $R$, $N$… peuvent être réglés à la main par simulation. L'auto-tuning les règle en calculant, par AD et par le théorème des fonctions implicites (IFT), le gradient d'une performance en boucle fermée par rapport à ces paramètres. C'est un sujet de recherche.

---

## Récapitulatif : ce qui change d'une méthode à l'autre

| Étape                 | Linear MPC                                     | Tube MPC                                                                                                                                        | Nonlinear MPC                                                                          |
| --------------------- | ---------------------------------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------- | -------------------------------------------------------------------------------------- |
| Modèle                | $x^+=Ax+Bu$                                    | $x^+=Ax+Bu+w$, $w\in\mathcal W$                                                                                                                 | $x^+=\hat f(x,u)$ (RK4 ou collocation)                                                 |
| Calcul hors ligne clé | DARE, puis $\mathcal X_f$ = maximal invariant  | DARE, $K$, **mRPI $\mathcal E$**, contraintes $\ominus\mathcal E$ et $\ominus K\mathcal E$, puis $\mathcal X_f$ dans les contraintes resserrées | linéarisation, LQR local, $\mathcal X_f$ ellipsoïdal (difficile), transcription en NLP |
| Problème en ligne     | QP (convexe)                                   | QP sur $(z,v)$ avec $x\in z_0\oplus\mathcal E$                                                                                                  | NLP (non convexe) : SQP ou IPM                                                         |
| Entrée appliquée      | $u_0^\star$                                    | $K(x-z_0^\star)+v_0^\star$                                                                                                                      | $u_0^\star$                                                                            |
| Garantie              | stabilité asymptotique + faisabilité récursive | contraintes pour tout $w$ + convergence vers $\mathcal E$                                                                                       | comme en linéaire, si les terminal ingredients sont valides ; optimum local seulement  |
| Piège principal       | feasible set réduit par $\mathcal X_f$         | $\mathcal W$ trop grand, contraintes resserrées vides                                                                                           | mauvais warm start, temps de calcul                                                    |
