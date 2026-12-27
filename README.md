# Sistema Robótico Móvel para Contagem Autônoma de Estoques Baseado em YOLO

**Projeto:** Sistema Robótico Móvel para Contagem Autônoma de Estoques Baseado em YOLO

**Bolsista:** Carolina da Silva Santos

**Número Processo FAPESP:** 2025/01066-2

Projeto de Iniciação Científica financiado pela Fundação de Amparo à Pesquisa do Estado de São Paulo (FAPESP). Sistema para navegação autônoma e contagem automatizada de caixas em ambientes internos utilizando o robô móvel LIMO Pro (AgileX), ROS 2 Foxy, Nav2 e YOLOv11.

## Estrutura do repositório

```
carolina_ros2_ws/
├── src/
│   ├── limo_ros2/
│   ├── OrbbecSDK_ROS2/
│   ├── limo_waypoint_nav/
│   ├── limo_image_saver/
│   └── yolo_processing/
mapping/
├── mapa-dc-atualizado.pgm
├── mapa-dc-atualizado.png
├── mapa-dc-atualizado.yaml
visao-computacional-YOLO.ipynb
README.md
```

## Visão Geral do Sistema

A arquitetura proposta integra três componentes principais:
navegação robótica, visão computacional e gerenciamento
da missão. A comunicação entre os componentes é realizada
por meio de tópicos e ações do ROS 2.

<img width="2225" height="938" alt="arquitetura-sistema-cic drawio-_1_" src="https://github.com/user-attachments/assets/2c0f1957-c3c3-432b-8bde-a55c033e445c" />


- **Robótica:** Mapeamento do ambiente (arquivos de mapa em `mapping/`), definição dos waypoints e navegação autônoma via Nav2, incluindo chegada e estabilização do robô em cada ponto.
- **Visão Computacional:** Modelo YOLOv11 treinado a partir de um dataset próprio (`best.pt`) para detectar e contar caixas nas imagens capturadas pelo robô.
- **Gerenciamento da Missão:** Coordena a execução sequencial da missão a partir dos waypoints configurados em arquivo YAML (`points_mission1.yaml` ou `points_mission2.yaml`). Ao atingir cada ponto, o robô captura a imagem e a encaminha para inferência pelo YOLO. Ao final do percurso, o resumo da contagem é publicado em um tópico ROS 2 (`/yolo_mission_summary`).

### Fluxo de Execução

1. `limo_waypoint_nav` lê os waypoints e envia cada meta ao Nav2 (`navigate_to_pose`).
2. Ao alcançar um waypoint, publica o índice em `/waypoint_reached`.
3. `limo_image_saver` aguarda a estabilização do robô (3 segundos), captura a imagem da câmera através de `/camera/color/image_raw`, salva em disco e publica em `/camera/image_at_waypoint`.
4. `yolo_processing` processa a imagem recebida, detecta e conta as caixas, salva a imagem anotada e registra a contagem em `results.txt`.
5. Ao concluir o último waypoint, `limo_waypoint_nav` publica em `/mission_finished` e `yolo_processing` publica o total acumulado em `/yolo_mission_summary`, além de salvar um arquivo .txt com o resumo da missão.

## Pacotes ROS 2 em `carolina_ros2_ws/src`

- **`limo_ros2/limo_bringup` (`limo_bringup`):** Pacote padrão da plataforma robótica, com a inicialização da base do robô LIMO, LiDAR e transformadas TF (`limo_start.launch.py`), além da configuração e inicialização da pilha de navegação Nav2 com o mapa do ambiente e RViz (`limo_nav2.launch.py`).

- **`OrbbecSDK_ROS2/orbbec_camera` (`orbbec_camera`):** Driver ROS 2 padrão da plataforma robótica da câmera RGB-D Orbbec Dabai (`dabai.launch.py`), responsável por publicar o fluxo de imagens coloridas em `/camera/color/image_raw`.

- **`limo_waypoint_nav`:** Nó criado para gerenciamento a missão (`waypoint_nav`). Carrega os waypoints (`x`, `y`, `yaw`) dos arquivos YAML, aciona o Nav2 sequencialmente, publica o waypoint atingido em `/waypoint_reached`, aguarda o intervalo de captura e publica `/mission_finished` ao término da rota.

- **`limo_image_saver`:** Nó criado para captura de imagens (`image_saver`). Escuta `/camera/color/image_raw` e `/waypoint_reached`; após 3 segundos da chegada em cada ponto, salva a imagem em `captured_images/` e republica no tópico `/camera/image_at_waypoint`.

- **`yolo_processing`:** Nó criado para visão computacional (`yolo_node`). Escuta `/camera/image_at_waypoint`, `/waypoint_reached` e `/mission_finished`; aplica o modelo YOLOv11 (`best.pt`) para detectar e contar caixas, gera imagens anotadas e o arquivo `results.txt` em `output/`, e publica o resumo final em `/yolo_mission_summary`.

## Comunicação entre os Nós ROS 2

A comunicação entre os componentes do sistema é realizada por meio de tópicos ROS 2, utilizados para transmitir informações sobre a navegação, captura de imagens e processamento por visão computacional.

| Tópico | Tipo de mensagem | Descrição |
|---|---|---|
| `/camera/color/image_raw` | `sensor_msgs/msg/Image` | Imagens RGB publicadas pela câmera Orbbec. |
| `/waypoint_reached` | `std_msgs/msg/Int32` | Sinaliza o índice do waypoint alcançado pelo robô. |
| `/camera/image_at_waypoint` | `sensor_msgs/msg/Image` | Imagem capturada e disponibilizada para processamento pelo YOLO. |
| `/mission_finished` | `std_msgs/msg/Bool` | Sinaliza a conclusão da missão de navegação. |
| `/yolo_mission_summary` | `std_msgs/msg/String` | Publica o resumo final da contagem de caixas da missão. |

Além dos tópicos, o pacote `limo_waypoint_nav` utiliza a ação `NavigateToPose`, disponibilizada pelo Nav2, para enviar metas de navegação e acompanhar o resultado de cada deslocamento.

## Modelo de Visão Computacional

O sistema utiliza o modelo **YOLO11s**, da família YOLO, treinado por meio de fine-tuning para a tarefa de detecção de caixas em ambientes de estoque. O processo de treinamento e avaliação do modelo está contido no arquivo `visao-computacional-YOLO.ipynb`.

O modelo foi adaptado para identificar uma classe principal (`box`), permitindo a detecção e contagem de objetos nas imagens capturadas durante as missões.

Os pesos resultantes do treinamento estão armazenados no arquivo `best.pt`, utilizado pelo nó `yolo_processing` durante a inferência.

Durante o processamento, o modelo realiza a detecção dos objetos presentes na imagem, aplica os critérios de confiança definidos na configuração e gera imagens anotadas com as caixas delimitadoras (*bounding boxes*) correspondentes às detecções.

O resultado de cada processamento é registrado para posterior análise da contagem realizada pelo sistema.

## Configuração das Missões

Os pontos de navegação são definidos em arquivos YAML, que armazenam as coordenadas e orientações dos waypoints no sistema de referência do mapa.

Atualmente, estão disponíveis duas configurações de missão:

- `points_mission1.yaml`: configuração dos pontos de navegação da primeira missão.
- `points_mission2.yaml`: configuração dos pontos de navegação da segunda missão.

Cada waypoint é definido por três parâmetros:

- `x`: coordenada de posição no eixo X, em metros.
- `y`: coordenada de posição no eixo Y, em metros.
- `yaw`: orientação angular do robô, em radianos.

O nó `waypoint_nav` realiza a leitura desses parâmetros e envia sequencialmente as metas de navegação ao Nav2.

Para executar uma missão com outros pontos de captura, basta atualizar as coordenadas e orientações no arquivo YAML correspondente, respeitando o sistema de referência utilizado pelo mapa.

## Arquivos de mapa

A pasta `mapping` contém os arquivos referentes ao mapa previamente construído do Departamento de Computação da UFSCar, utilizado como referência para a navegação autônoma do robô.

O mapeamento do ambiente foi realizado utilizando o **SLAM Toolbox**, ferramenta do ROS 2 que permite a construção de mapas de ocupação (*Occupancy Grid Maps*) a partir dos dados dos sensores do robô, combinando informações de odometria e do sensor LiDAR para representar espacialmente o ambiente.

O processo gerou dois arquivos principais:

- **`.pgm`**: arquivo de imagem que representa o mapa de ocupação, identificando paredes, obstáculos e áreas livres do ambiente. Os pixels representam diferentes estados de ocupação, permitindo que o robô reconheça as regiões navegáveis.
- **`.yaml`**: arquivo de configuração que armazena os metadados associados ao mapa, como resolução espacial (metros por pixel), posição de origem (*origin*), limiares de ocupação e o caminho para o arquivo `.pgm` correspondente.

Esses arquivos são carregados pelo **Nav2 (Navigation2)** durante a inicialização do sistema de navegação, permitindo que o robô utilize o mapa como referência para sua localização, planejamento de trajetórias e deslocamento autônomo entre os pontos de captura definidos para a missão de contagem de caixas.

## Arquivos Gerados e Resultados

Durante a execução das missões, o sistema gera arquivos utilizados para armazenar e analisar os resultados da navegação e da detecção de caixas.

Os principais arquivos gerados são:

- **Imagens capturadas:** imagens RGB obtidas pela câmera do robô em cada waypoint, armazenadas no diretório `captured_images/`.
- **Imagens anotadas:** imagens processadas pelo YOLO, contendo as detecções realizadas e suas respectivas caixas delimitadoras.
- **`results.txt`:** arquivo de registro das contagens realizadas em cada imagem, incluindo o resultado consolidado da missão.
- **Resumo da missão:** informações sobre a quantidade total de caixas detectadas, disponibilizadas também pelo tópico `/yolo_mission_summary`.

<img width="640" height="480" alt="image" src="https://github.com/user-attachments/assets/1d88a86e-d457-4243-b505-fb1713b31ebf" />


## Arquivos ROSbag

Foram registrados arquivos `rosbag2` das execuções das missões, que, em razão das limitações de tamanho de arquivos impostas pelo GitHub, não foram adicionados neste repositório. Cada diretório rosbag contém:

- Um banco SQLite `*.db3` com as mensagens gravadas durante a execução
- Um arquivo `metadata.yaml` com metadados da gravação

Esses arquivos permitem inspecionar e reproduzir missões offline sem precisar do robô físico, a partir dos comandos:

```bash
ros2 bag info <pasta_do_rosbag>
ros2 bag play <pasta_do_rosbag>
```

Esses registros permitem consultar os resultados de cada ponto de captura e realizar análises posteriores sobre o desempenho do sistema.

# Como Executar o Projeto

## Pré-requisitos

Para executar o projeto, são necessários:

- **Ubuntu 20.04:** sistema operacional utilizado no ambiente de desenvolvimento.
- **ROS 2 Foxy:** middleware utilizado para integração e comunicação entre os componentes.
- **Nav2:** pilha de navegação autônoma do ROS 2.
- **SLAM Toolbox:** ferramenta utilizada na etapa de mapeamento do ambiente.
- **Python 3:** linguagem utilizada no desenvolvimento dos nós de processamento.
- **Ultralytics:** biblioteca utilizada para execução do modelo YOLO11.
- **Colcon:** ferramenta de compilação dos pacotes ROS 2.

## Execução 

O sistema foi desenvolvido para utilização com o robô móvel **LIMO Pro (AgileX)**, equipado com sensor LiDAR e câmera RGB-D Orbbec Dabai.

Todos os comandos de build e execução devem ser feitos a partir do workspace `carolina_ros2_ws` (em ambiente ROS 2 Foxy).

Alterar arquivo de missão conforme a missão a ser executada no arquivo `limo_waypoint_nav.py`.

### 1. Compilação (Build)

```bash
# Carregar o ambiente ROS 2
source /opt/ros/foxy/setup.bash

# Carregar o worskpace
cd carolina_ros2_ws

# Buildar todos os pacotes
colcon build

# Buildar especificamente um pacote que tenha sido modificado
colcon build --packages-select [nome-pacote]
```

### 2. Configuração do Ambiente (Source)

Em cada terminal utilizado antes de rodar os nós:

```bash
# Source do seu código
source install/setup.bash
```

### 3. Execução dos Nós

Execute cada comando em um terminal separado (lembrando de dar `source` em cada um):

```bash
# 1. Base do robô, LiDAR e odometria
ros2 launch limo_bringup limo_start.launch.py # odom
```

```bash
# 2. Câmera Orbbec Dabai
ros2 launch orbbec_camera dabai.launch.py # câmera
```

```bash
# 3. Salvamento de imagens nos waypoints
ros2 run limo_image_saver image_saver # salvamento de imagens
```

```bash
# 4. Detecção e contagem de caixas com YOLO
ros2 run yolo_processing yolo_node # detecção e contagem
```

```bash
# 5. Pilha de navegação (Nav2)
ros2 launch limo_bringup limo_nav2.launch.py # navegação
```

```bash
# 6. Iniciar missão por waypoints
ros2 run limo_waypoint_nav waypoint_nav # iniciar missão
```
## Documentação LIMO Pro AgileX

[1] https://github.com/agilexrobotics/limo_pro_doc/blob/master/Limo%20Pro%20user%20manual(EN).md
