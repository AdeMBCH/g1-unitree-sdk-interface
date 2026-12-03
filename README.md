# Unitree G1 — interface de commande

Ce dépôt contient l'interface qui transmet des consignes de vitesse au
contrôleur de marche Unitree G1 via **CycloneDDS et le SDK Unitree Python**.
Il s'agit d'un extrait autonome de l'interface SDK : les sources qui produisent
les consignes ne sont pas incluses.

## Commandes envoyées

Le fichier [`sdk_worker.py`](sdk_worker.py) reçoit des consignes exprimées en
`(vx, vy, vyaw)`, en m/s et rad/s, puis appelle uniquement les méthodes de
locomotion suivantes :

```python
client.Move(vx, vy, vyaw, continous_move=False)
client.StopMove()
```

La transmission utilise l'interface du contrôleur de marche Unitree, et non
une commande directe des moteurs ou des articulations. Les valeurs autorisées
sont limitées dans le code ; elles constituent des limites logicielles de
démonstration, pas des spécifications du constructeur.

Le processus surveille la fraîcheur des commandes et du flux d'état du robot.
Une commande trop ancienne, la perte d'état ou le relâchement du dispositif
d'autorisation provoque une demande d'arrêt. Après une perte de l'état ou une
erreur de locomotion, une nouvelle autorisation est nécessaire. Le code
n'implémente pas de détection d'obstacles.

**Limite de sécurité :** `StopMove` est une demande logicielle et ne remplace
pas un arrêt d'urgence. En cas de panne ou de perte réseau, sa réception n'est
pas garantie. Les limites, les axes et le comportement de la version logicielle
doivent être validés sur le robot, conformément aux procédures de son propriétaire.

## Interface d'entrée

Le processus est lancé par une application parente qui lui transmet les
commandes sur un socket local. Chaque paquet, au format binaire little-endian
`<Qdddd?>`, contient un numéro de séquence, un horodatage monotone, `vx`, `vy`,
`vyaw` et un booléen d'autorisation. Les messages mal formés, rejoués, périmés
ou hors limites sont rejetés. Le processus vérifie la réception de `rt/lowstate`
avant d'autoriser un mouvement et initialise le SDK sur l'interface réseau
explicitement fournie.

L'option `--real` active les appels au SDK ; sans elle, le processus est en
mode test et ne contacte pas le robot. Ce fichier est une interface destinée à
être intégrée par une application parente : il n'est pas à lancer seul avec un
descripteur de socket arbitraire.

## Tests

Les tests de sécurité standard n'exigent ni SDK ni robot :

```bash
python3 -m unittest discover -s tests -p test_safety.py -v
```

Un test complémentaire vérifie le passage par le SDK sur l'interface locale
`lo` et le domaine DDS **97**, avec un service factice ; aucun robot n'est
contacté. Il nécessite le [SDK Python Unitree](https://github.com/unitreerobotics/unitree_sdk2_python)
et les bindings CycloneDDS compatibles déjà installés :

```bash
python3 -m unittest discover -s tests -p test_sdk_loopback.py -v
```

Un succès de ces tests ne prouve pas le comportement du G1 physique. La version
du SDK, celle de CycloneDDS et le firmware doivent être vérifiés ensemble avant
un essai réel.
