# Glossaire MPC – tous les objets du cours, à comparer un à un

Notations : système $x^+ = f(x,u)$, ou $x^+ = Ax+Bu$ en linéaire ; contraintes $x\in\mathcal X$, $u\in\mathcal U$ ; perturbation $w\in\mathcal W$ (bornée) ; horizon $N$.
Le numéro entre crochets renvoie au cours : [L4] = cours 04, etc.

---

## 0. Ce que change chaque mot ajouté

Le cours fabrique ses objets en empilant des qualificatifs. Pour chaque mot, voici ce qu'il ajoute.

| Mot ajouté | Ce que ça veut dire | Exemple |
|---|---|---|
| **positive invariant** (ou juste *invariant*) | Système **autonome** (pas d'entrée, ou contrôleur déjà fixé) : une fois dedans, on y reste pour toujours. | $\mathcal O$, $\mathcal O_\infty$ |
| **control** | On peut **choisir** l'entrée : il **existe** un $u\in\mathcal U$ qui garde l'état dans l'ensemble. | $\mathcal C$, $\mathcal C_\infty$ |
| **robust** | Ça doit marcher **pour toutes** les perturbations $w\in\mathcal W$ (pire cas). On passe de « $\exists$ trajectoire OK » à « $\forall w$, OK ». | $\mathcal O_\mathcal W$, $\mathrm{pre}_\mathcal W$, robust MPC |
| **maximal** ($\infty$ en indice) | Le **plus grand** ensemble ayant la propriété, à l'intérieur des contraintes. Il contient tous les autres. | $\mathcal O_\infty$, $\mathcal C_\infty$ |
| **minimal** | Le **plus petit** ensemble ayant la propriété. Utilisé pour borner une erreur. | $\mathcal F_\infty$ (mRPI) |
| **pre-** | Un pas en **arrière** : les états qui arrivent dans l'ensemble en **un** pas. | $\mathrm{pre}(\mathcal S)$ |
| **terminal** | Concerne le **dernier** état de l'horizon, $x_N$. Il remplace « ce qui se passe après $N$ ». | $\mathcal X_f$, $V_f$ |
| **feasible** | Les états pour lesquels le problème d'optimisation **a une solution**. | $\mathcal X_N$ |
| **recursive(ly)** | La propriété est **conservée au pas suivant** en boucle fermée. | recursive feasibility |
| **nominal** | On **ignore** la perturbation ($w=0$) dans les prédictions. | nominal MPC, trajectoire nominale $z$ |
| **open-loop** (prédiction) | On optimise une **séquence fixe** d'entrées $u_0,\dots,u_{N-1}$, la même quelle que soit la perturbation future. | robust open-loop MPC |
| **closed-loop** (prédiction) | On optimise des **politiques** $\mu_i(x_i)$ : les entrées futures réagiront aux perturbations. | disturbance feedback, tube MPC |
| **soft** | Les contraintes d'état peuvent être **violées** moyennant une pénalité (variables d'écart). | soft-constrained MPC |
| **tracking** | Suivre une **référence** $r\neq0$ au lieu de ramener l'état à 0. | MPC for tracking |
| **offset-free** | Suivi **sans erreur statique**, même avec une perturbation constante inconnue. | offset-free MPC |
| **tube** | La vraie trajectoire reste dans un **tube** $z_i\oplus\mathcal E$ autour d'une trajectoire nominale. | tube MPC |
| **nonlinear (NMPC)** | Modèle $f$ non linéaire, donc un problème non convexe (NLP). | NMPC |
| **explicit** | La loi $u=\kappa(x)$ est **pré-calculée hors ligne**, au lieu de résoudre un QP en ligne. | explicit MPC |

---

## 1. Les ensembles (sets) – tableau comparatif

| Ensemble | Notation | Système | Définition en une phrase | Taille |
|---|---|---|---|---|
| Positive invariant set | $\mathcal O$ | autonome $x^+=f(x)$ | Si $x\in\mathcal O$, alors $f(x)\in\mathcal O$ : on ne sort jamais. | quelconque |
| Maximal positive invariant set | $\mathcal O_\infty$ | autonome | Le plus grand invariant contenu dans $\mathcal X$ (et contenant 0) : **tous** les états à partir desquels on ne viole jamais les contraintes. | max |
| Control invariant set | $\mathcal C$ | avec entrée $x^+=f(x,u)$ | Si $x\in\mathcal C$, **il existe** $u\in\mathcal U$ tel que $f(x,u)\in\mathcal C$. | quelconque |
| Maximal control invariant set | $\mathcal C_\infty$ | avec entrée | Le plus grand control invariant dans $\mathcal X$ : c'est le **mieux que puisse faire n'importe quel contrôleur**. | max |
| Robust positive invariant set (RPI) | $\mathcal O_\mathcal W$ | autonome + bruit $x^+=f(x,w)$ | Si $x\in\mathcal O_\mathcal W$, alors $f(x,w)\in\mathcal O_\mathcal W$ **pour tout** $w\in\mathcal W$. | quelconque |
| Minimal robust invariant set (mRPI) | $\mathcal F_\infty$ ou $\mathcal E$ | $e^+=(A+BK)e+w$ | Le plus **petit** RPI : la région où l'erreur finit par rester. C'est la section du tube. | min |
| Terminal set | $\mathcal X_f$ | boucle fermée avec $\kappa_f$ | Ensemble imposé à $x_N$ : invariant sous la loi locale $\kappa_f$ (souvent LQR) et à l'intérieur des contraintes. | choisi |
| Robust terminal set | $\mathcal X_f$ (robust) | $x^+=(A+BK)x+w$ | Pareil, mais **robustement** invariant, ou bien invariant dans les contraintes **resserrées** (tube). | choisi |
| Feasible set | $\mathcal X_N$ | MPC à horizon $N$ | États $x_0$ pour lesquels le problème MPC a une solution. Avec $\mathcal X_f$ invariant, $\mathcal X_N$ est invariant en boucle fermée. | grandit avec $N$ |
| Region of attraction | — | boucle fermée | États depuis lesquels le système commandé converge en respectant les contraintes. Avec un $\mathcal X_f$ adéquat, c'est $\mathcal X_N$. | — |
| Tightened constraints | $\mathcal X\ominus\mathcal E$, $\mathcal U\ominus K\mathcal E$ | nominal | Contraintes **rétrécies** imposées à la trajectoire nominale, pour que la vraie trajectoire respecte les vraies contraintes. | < $\mathcal X$ |

### Définitions formelles [L4], [L7]

- **Positive invariant :** $x\in\mathcal O \Rightarrow f(x)\in\mathcal O$. Condition géométrique : $\mathcal O\subseteq \mathrm{pre}(\mathcal O)$.
- **Control invariant :** $x\in\mathcal C \Rightarrow \exists u\in\mathcal U:\ f(x,u)\in\mathcal C$. Condition : $\mathcal C\subseteq \mathrm{pre}(\mathcal C)$, avec le pre-set « avec entrée ».
- **Robust positive invariant :** $x\in\mathcal O_\mathcal W \Rightarrow f(x,w)\in\mathcal O_\mathcal W\ \ \forall w\in\mathcal W$. Condition : $\mathcal O_\mathcal W\subseteq \mathrm{pre}_\mathcal W(\mathcal O_\mathcal W)$.
- **Maximal invariant, algorithme (le même pour $\mathcal O_\infty$, $\mathcal C_\infty$ et la version robuste, seul le pre change) :** on part de $\Omega_0=\mathcal X$ et on itère
$$\Omega_{i+1} = \mathrm{pre}(\Omega_i)\cap\Omega_i$$
  jusqu'à $\Omega_{i+1}=\Omega_i$. On part du **grand** ensemble et on rétrécit.
- **Minimal robust invariant :**
$$\mathcal F_\infty = \bigoplus_{k=0}^{\infty} A_K^k\,\mathcal W,\qquad A_K=A+BK$$
  On part de $\{0\}$ et on **grossit** : $\Omega_{i+1}=\Omega_i\oplus A_K^i\mathcal W$.
- **Invariant set → contrôleur :** un $\mathcal C$ donne une loi qui respecte les contraintes, $\kappa(x)=\arg\min_u\{g(x,u)\mid f(x,u)\in\mathcal C\}$. Elle respecte les contraintes, mais **ne garantit pas** la convergence.
- **Lien avec le MPC :** le MPC est une façon de décrire **implicitement** un control invariant set, facile à calculer en ligne.
- **Polyédral vs ellipsoïdal [L4] :**
  - un invariant polyédral peut représenter le maximal, mais devient complexe au-delà d'environ 5 à 10 états, et le MPC reste un QP ;
  - un invariant ellipsoïdal est plus petit mais de complexité fixe, et le MPC devient un QCQP.

---

## 2. Opérations sur les ensembles [L4], [L7]

| Opération | Formule | En une phrase |
|---|---|---|
| Pre-set (autonome) | $\mathrm{pre}(\mathcal S)=\{x\mid f(x)\in\mathcal S\}$ | États qui arrivent dans $\mathcal S$ en un pas. |
| Pre-set (avec entrée) | $\mathrm{pre}(\mathcal S)=\{x\mid \exists u\in\mathcal U,\ f(x,u)\in\mathcal S\}$ | États pour lesquels **une** entrée amène dans $\mathcal S$. Le calcul demande une projection. |
| Robust pre-set | $\mathrm{pre}_\mathcal W(\Omega)=\{x\mid f(x,w)\in\Omega\ \forall w\in\mathcal W\}$ | États qui arrivent dans $\Omega$ **quel que soit** $w$. En linéaire, $=\{x\mid FAx\le f-h_\mathcal W(F)\}$. |
| Minkowski sum | $\mathcal P\oplus\mathcal Q=\{x+y\mid x\in\mathcal P,\ y\in\mathcal Q\}$ | **Grossir** un ensemble par un autre. Sert à construire le tube $z\oplus\mathcal E$ et le mRPI. |
| Pontryagin difference | $\mathcal A\ominus\mathcal B=\{x\mid x+e\in\mathcal A\ \forall e\in\mathcal B\}$ | **Rétrécir** : les points qui restent dans $\mathcal A$ même décalés par n'importe quel $e\in\mathcal B$. Sert au resserrement des contraintes. |
| Support function | $h_\mathcal W(F)=\max_{w\in\mathcal W}Fw$ (ligne par ligne) | De combien chaque contrainte doit être resserrée à cause du bruit. Calculé hors ligne. |
| Projection | $\{x\mid \exists y,\ (x,y)\in\mathcal P\}$ | Éliminer des variables. Coûteux : le nombre de facettes peut exploser. |
| Polyhedron / polytope | $\{x\mid Ax\le b\}$ | Intersection de demi-espaces. Un polytope est un polyèdre **borné**. |
| Convex hull | $\mathrm{conv}(S)$ | Plus petit convexe contenant $S$. Minkowski-Weyl : un polytope admet une représentation H ($Ax\le b$) et une représentation V ($\mathrm{conv}\{v_i\}$). |

> ⚠ Ne pas confondre : $\oplus$ **grossit** (pour le tube et pour $\mathcal E$), $\ominus$ **rétrécit** (pour les contraintes resserrées).

---

## 3. Notions de faisabilité et de stabilité [L2], [L5], [L7]

| Notion | En une phrase |
|---|---|
| **Feasibility** | Le problème MPC a une solution à l'état courant. |
| **Recursive feasibility** | Si le problème est faisable maintenant, il le reste à tous les instants suivants en boucle fermée. Garanti par un $\mathcal X_f$ invariant. |
| **Lyapunov stability** | Partir près de l'origine garantit de rester près : $\forall\varepsilon,\ \exists\delta:\ \lVert x_0\rVert\le\delta\Rightarrow\lVert x_k\rVert<\varepsilon$. |
| **Asymptotic stability** | Stable, et en plus $x_k\to0$. |
| **Lyapunov function** | $V(x)>0$ qui **décroît** le long des trajectoires. En MPC, c'est le coût optimal $J^\star(x)$. |
| **Robust invariance** (robust MPC) | Les contraintes sont respectées et le problème reste faisable **pour toutes** les perturbations. |
| **Robust stability** (tube MPC) | L'état converge vers l'**ensemble** $\mathcal E$ (et non vers 0) : $\mathrm{dist}(x_k,\mathcal E)\to0$. |
| **Input-to-State Stability (ISS)** | L'état converge vers une région autour de 0 dont la taille dépend de la taille du bruit. C'est ce qu'on obtient en appliquant un MPC nominal à un système bruité ($J^\star$ continu). |

**Conditions de stabilité du MPC (« standing assumptions ») [L5] :**
1. le stage cost $l(x,u)$ est défini positif ;
2. $\mathcal X_f$ est invariant sous la loi locale $\kappa_f$, avec $\mathcal X_f\subseteq\mathcal X$ et $\kappa_f(x)\in\mathcal U$ sur $\mathcal X_f$ ;
3. $V_f$ est une fonction de Lyapunov sur $\mathcal X_f$ : $V_f(x^+)-V_f(x)\le -l(x,\kappa_f(x))$.

Alors le MPC est récursivement faisable et stable, et $\mathcal X_N$ est invariant.

**Choix standard (linéaire, quadratique) :**
- $\kappa_f(x)=K_{LQR}x$ ;
- $V_f(x)=x^TPx$, avec $P$ solution de l'équation de Riccati (DARE) ;
- $\mathcal X_f$ = maximal invariant set de $x^+=(A+BK)x$ sous les contraintes $\mathcal X_f\subseteq\mathcal X$ et $K\mathcal X_f\subseteq\mathcal U$.

---

## 4. Les variantes de MPC – tableau comparatif

| Variante | Ce qui change par rapport au MPC de base | Garantie | Prix à payer |
|---|---|---|---|
| **Receding horizon / MPC de base** [L1, L5] | On résout un problème à horizon fini, on applique $u_0^\star$, puis on recommence. | aucune en général | peut perdre faisabilité et stabilité |
| **MPC avec terminal cost + terminal set** [L5] | On ajoute $V_f(x_N)$ et la contrainte $x_N\in\mathcal X_f$ pour « simuler » l'horizon infini. | faisabilité récursive et stabilité | région d'attraction réduite, $\mathcal X_f$ à calculer |
| **MPC avec $x_N=0$** [L5] | Cas particulier où $\mathcal X_f=\{0\}$. | idem | feasible set très petit |
| **MPC sans terminal set** [L6] | On retire $x_N\in\mathcal X_f$ et on compte sur un $N$ assez grand. | seulement si $N$ est grand et $x_0$ proche de 0 | région d'attraction difficile à caractériser |
| **Soft-constrained MPC** [L6] | Variables d'écart (slack) $\epsilon_i\ge0$ : $H_xx_i\le k_x+\epsilon_i$, pénalisées par $\epsilon^TS\epsilon+s\lVert\epsilon\rVert_{1/\infty}$. Les contraintes d'**entrée** restent dures. | toujours faisable | pas de garantie de stabilité si le système est instable |
| **MPC for tracking** [L6] | On calcule une cible $(x_s,u_s)$ telle que $x_s=Ax_s+Bu_s$ et $Cx_s=r$, puis on régule les écarts $\Delta x=x-x_s$, $\Delta u=u-u_s$ (delta-formulation). | suivi d'une référence constante | les contraintes et $\mathcal X_f$ se décalent ; $\mathcal X_f$ peut être mis à l'échelle ($\alpha\mathcal X_f$) |
| **Offset-free MPC** [L6] | On augmente le modèle avec $d^+=d$ ($B_d$, $C_d$), on estime $(\hat x,\hat d)$ avec un observateur, et on recalcule la cible avec $\hat d$. | $y\to r$ sans erreur statique, si la boucle converge et que $n_d=n_y$ | modèle augmenté à rendre observable |
| **Nominal MPC sur un système bruité** [L7b] | On ignore $w$. | ISS (convergence vers un voisinage de 0) | aucune garantie de contraintes ; la région d'attraction est inconnue |
| **Robust open-loop MPC** [L7a] | On impose les contraintes pour **toutes** les séquences $w$, avec une séquence d'entrées fixe. Cela revient à un MPC nominal avec contraintes resserrées : $x_i\in\mathcal X\ominus\mathcal A_i\mathcal W^i$. | invariance robuste | **très conservateur** : petite région d'attraction (« ne pas l'utiliser en pratique ») |
| **Closed-loop (feedback) robust MPC** [L7b] | On optimise des **politiques** $\mu_i(x)$, car les entrées futures réagiront au bruit. | invariance robuste | arbitraire = intractable, donc on impose une structure (voir ci-dessous) |
| **Tube MPC** [L7b] | $u=K(x-z)+v$ : on optimise la trajectoire **nominale** $(z,v)$ sous les contraintes resserrées $\mathcal X\ominus\mathcal E$ et $\mathcal U\ominus K\mathcal E$, avec $x_0\in z_0\oplus\mathcal E$. | invariance robuste, convergence vers $\mathcal E$ | il faut connaître $\mathcal W$ ; sous-optimal ; feasible set plus petit que le nominal |
| **Nonlinear MPC (NMPC)** [L5, L8] | Modèle $x^+=f(x,u)$ non linéaire, donc problème NLP non convexe. | même théorie (mêmes hypothèses sur $\mathcal X_f$ et $V_f$) | calcul difficile : optima locaux ; $\mathcal X_f$ et $V_f$ dures à calculer |
| **Explicit MPC** [L9] | On résout le QP paramétrique **hors ligne** : $u^\star(x)$ est affine par morceaux sur des régions polyédrales. En ligne, on cherche la région puis on évalue $F_ix+g_i$. | même solution exacte que le QP | uniquement pour les petits problèmes (nombre de régions exponentiel) |

**Structures possibles des politiques en robust MPC « closed-loop » [L7b] :**
- **Pre-stabilization :** $\mu_i(x)=Kx+v_i$ avec $K$ fixe. Simple mais conservateur.
- **Linear feedback :** $\mu_i(x)=K_ix+v_i$ en optimisant les $K_i$. Problème **non convexe**.
- **Disturbance feedback :** $\mu_i=\sum_{j<i}M_{ij}w_j+v_i$. Équivalent au précédent mais **convexe**, et coûteux.
- **Tube MPC :** $\mu_i(x)=v_i+K(x-\bar x_i)$. Simple et efficace.

**Coût en présence de bruit [L7a]** (quatre façons d'éliminer la dépendance en $w$) : espérance $\mathbb E[J]$, variance, pire cas $\max_w J$, ou nominal $J(x_0,u,0)$. Le cours utilise le nominal.

---

## 5. Objets de base du contrôle optimal [L1], [L2]

- **Stage cost $l(x,u)$ :** coût d'être en $x$ et d'appliquer $u$ à chaque pas, typiquement $x^TQx+u^TRu$.
- **Terminal cost $V_f(x_N)$ :** approxime la « queue » du coût après l'horizon.
- **Horizon $N$ :** nombre de pas prédits. Un $N$ court peut déstabiliser ; un $N$ long rapproche de l'horizon infini.
- **Value function / optimal cost $J^\star(x)$ ou $V_N^\star(x)$ :** coût optimal depuis $x$. C'est la fonction de Lyapunov du MPC.
- **Receding horizon :** on n'applique que le **premier** coup, puis on réoptimise au pas suivant.
- **LQR (horizon infini, sans contraintes) :** $u=Kx$ avec $K=-(R+B^TPB)^{-1}B^TPA$, où $P$ est solution de la DARE. Il donne le terminal cost et le terminal controller standards.
- **Finite-horizon LQR :** récursion de Riccati en arrière ; le gain dépend du temps. Pas de garantie de stabilité si $N$ est trop court.
- **Dynamic programming / principe d'optimalité / Bellman :** la queue d'une trajectoire optimale est elle-même optimale, ce qui donne une récursion en arrière.
- **Lyapunov function :** $V>0$ hors de 0, avec $V(x^+)-V(x)<0$ ; prouve la stabilité.
- **Infinite-horizon optimal control :** ce qu'on voudrait résoudre. C'est stable et invariant, mais il y a une infinité de variables.

---

## 6. Optimisation [L3], [L8], [L9]

- **Convex set :** contient le segment entre deux de ses points. **Convex function :** sa corde est au-dessus du graphe.
- **Convex problem :** fonction objectif convexe et ensemble admissible convexe, donc tout minimum local est global.
- **LP :** objectif et contraintes linéaires ; la solution est sur un sommet.
- **QP :** objectif quadratique et contraintes linéaires. Un MPC linéaire avec coût quadratique est un QP.
- **QCQP :** contraintes quadratiques (par exemple un $\mathcal X_f$ ellipsoïdal).
- **NLP :** problème non linéaire (NMPC), non convexe en général.
- **Optimality conditions / KKT :** stationnarité + faisabilité primale et duale + complémentarité $\lambda_i\,g_i=0$.
- **Active set :** les contraintes satisfaites avec égalité. Si on le fixe, les KKT deviennent linéaires, d'où l'explicit MPC.
- **Critical region :** ensemble polyédral des $x$ partageant le même active set, sur lequel $u^\star(x)$ est affine.
- **Logarithmic barrier :** remplace $g_i(x)\le0$ par $-\tfrac1t\sum\log(-g_i(x))$ dans l'objectif.
- **Central path :** les minimiseurs du problème avec barrière quand $t\to\infty$ ; ils tendent vers l'optimum.
- **Interior-point method (barrier/path-following) :** on suit le central path avec des pas de Newton.
- **Descent method / Newton / line search :** on choisit une direction de descente, puis la longueur du pas.
- **SQP (Sequential Quadratic Programming) :** méthode de Newton pour un NLP, qui résout un QP à chaque itération.
- **Gauss-Newton :** approximation du Hessien pour les coûts de type moindres carrés ; elle évite les dérivées secondes.

---

## 7. Numérique du NMPC [L8]

- **Discretization :** passer de $\dot x=f_c(x,u)$ à $x^+=\hat f(x,u)$.
- **Explicit integration (Runge-Kutta, RK4) :** simulation pas à pas, indépendante du NLP.
- **Collocation :** on représente l'état sur chaque intervalle par un polynôme passant par des points de collocation $\theta_{k,j}$. Les équations deviennent des **contraintes** du NLP (intégration implicite).
- **Quadrature :** intégrale approchée par une somme pondérée $\sum_i w_i\,l(\theta_i)$.
- **Single shooting :**
  - variables : les **entrées** seulement ; les états sont obtenus par simulation ;
  - NLP petit et dense, sans contraintes d'égalité, et chaque itéré est une trajectoire valide ;
  - mauvais choix pour les systèmes instables et les horizons longs.
- **Multiple shooting :**
  - variables : entrées **et** états à chaque pas, avec des contraintes de continuité $x_{k+1}=\hat f(x_k,u_k)$ ;
  - NLP plus grand mais creux, plus robuste aux instabilités.
- **Règle pratique :** multiple shooting ou collocation pour le NMPC (instable, horizon long) ; single shooting pour peu d'entrées et un horizon court.
- **Dense vs sparse :** une formulation condensée donne de petites matrices pleines ; une formulation non condensée donne de grandes matrices creuses.
- **Algorithmic differentiation (AD) :** règle de la chaîne appliquée ligne par ligne au programme. Les dérivées sont exactes, pour le coût de quelques évaluations. Le **forward mode** donne $J\dot x$ en une passe.
- **Implicit function theorem (IFT) :** donne la dérivée de la **solution** du MPC par rapport aux paramètres, à partir des KKT, avec une seule résolution linéaire.
- **Auto-tuning :** gradient d'une performance en boucle fermée par rapport aux réglages $(Q,R,N,\dots)$ obtenu par AD + IFT. Le réglage devient un problème d'optimisation.

---

## 8. Modèles d'incertitude [L7a]

| Modèle | Forme | Traitement typique |
|---|---|---|
| Measurement / input bias | $f(x,u)+\theta$, $\theta$ constant | estimation de l'offset (offset-free MPC) |
| Linear parameter varying | $\sum_k\theta_k(A_kx+B_ku)$, $\theta$ constant inconnu | estimation ou adaptatif ; robuste très conservateur |
| Polytopic uncertainty | $\sum_k w_k(A_kx+B_ku)$, $w$ change à chaque pas | robust MPC (non couvert en détail) |
| Additive stochastic noise | $Ax+Bu+w$, loi de $w$ connue | stochastic MPC (recherche) |
| **Additive bounded noise** | $Ax+Bu+w$, $w\in\mathcal W$ borné | **cas du cours** : robust open-loop MPC, tube MPC |

---

## 9. Paires faciles à confondre

- **$\mathcal O_\infty$ vs $\mathcal C_\infty$ :** même idée (le maximal) ; la différence est l'entrée. $\mathcal O_\infty$ concerne un contrôleur **déjà fixé**, $\mathcal C_\infty$ concerne **le meilleur contrôleur possible**. On a toujours $\mathcal O_\infty\subseteq\mathcal C_\infty$.
- **Maximal invariant vs minimal robust invariant :** le maximal ($\mathcal O_\infty$, $\mathcal C_\infty$) est la plus grande région **sûre**, obtenue en rétrécissant depuis $\mathcal X$. Le minimal ($\mathcal F_\infty=\mathcal E$) est la plus petite région où **l'erreur** reste, obtenue en grossissant depuis $\{0\}$.
- **$\mathcal X_f$ vs $\mathcal X_N$ :**
  - $\mathcal X_f$ est une contrainte sur l'état **final** prédit, choisie par le concepteur ;
  - $\mathcal X_N$ est l'ensemble des états **initiaux** pour lesquels le MPC est faisable, et c'est un résultat ;
  - on a $\mathcal X_f\subseteq\mathcal X_N$, et $\mathcal X_N$ grandit avec $N$.
- **$\mathcal X_f$ (robust) vs $\mathcal E$ (tube) :**
  - $\mathcal X_f$ est un ensemble terminal pour la **trajectoire nominale**, situé dans les contraintes resserrées ;
  - $\mathcal E$ est la taille de la **section du tube** autour de la trajectoire nominale, et c'est lui qui fixe le resserrement.
- **Invariant vs robust invariant :** on passe de « pas de bruit » à « pour tout $w\in\mathcal W$ » ; le pre-set devient $\mathrm{pre}_\mathcal W$.
- **Robust open-loop MPC vs tube MPC :** les deux font un MPC nominal avec des contraintes resserrées. L'open-loop resserre de $\mathcal A_i\mathcal W^i$, une quantité qui **grandit** avec $i$ (très conservateur). Le tube resserre d'une quantité **constante** $\mathcal E$, grâce au feedback $K$ qui contracte l'erreur.
- **Nominal MPC vs robust MPC :** le nominal est simple, large et donne l'ISS, mais sans garantie sur les contraintes. Le robust garantit les contraintes pour tout $w$, mais il faut connaître $\mathcal W$ et il est plus conservateur.
- **Asymptotic stability vs robust stability vs ISS :** la première converge vers **0**. La robust stability converge vers l'**ensemble** $\mathcal E$. L'ISS converge vers une région dont la **taille dépend du bruit**.
- **Soft constraints vs robust constraints :** le soft **autorise** les violations pour rester faisable. Le robust **empêche** les violations en anticipant le pire cas.
- **Tracking vs offset-free :** le tracking vise $r$ avec un modèle parfait. L'offset-free vise $r$ **malgré** une perturbation constante inconnue, qu'il estime.
