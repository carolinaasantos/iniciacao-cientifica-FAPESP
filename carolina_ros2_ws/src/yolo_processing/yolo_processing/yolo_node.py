# Código para detecção e contagem de caixas utilizando YOLOv11 
# 
# Funcionamento: 
# 
# - Recebe imagens via tópico ROS2 (/camera/image_at_waypoint) 
# - Recebe o waypoint alcançado via (/waypoint_reached) 
# - Processa cada imagem com YOLO 
# - Salva imagens anotadas em output/run_[timestamp]/
# - Salva os resultados em results.txt 
# - Mantém contadores de imagens e caixas detectadas 
# - Publica resumo da missão ao final

# Importa as bibliotecas principais
from ultralytics import YOLO              # Framework YOLOv11 para detecção de objetos
import cv2                                # OpenCV para manipulação de imagens
import os                                 # Manipulação de diretórios e arquivos
import time                               # Biblioteca para tempo
from datetime import datetime             # Geração de timestamps para nomes de arquivos
from threading import Lock                # Controle de concorrência

# Importa bibliotecas ROS2
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String, Int32
from sensor_msgs.msg import Image         # Mensagem de imagem ROS2
from cv_bridge import CvBridge             # Conversão ROS Image -> OpenCV

import numpy as np

# ====================
# CAMINHOS PRINCIPAIS
# ====================

BASE_DIR = os.path.expanduser(
    '~/carolina_ros2_ws/src/yolo_processing/yolo_processing'
)

MODEL_DIR = os.path.join(BASE_DIR, "best.pt")     # Caminho do modelo YOLO treinado
OUTPUT_DIR = os.path.join(BASE_DIR, "output")     # Diretório onde imagens processadas serão salvas

# Nome da pasta da missão atual
mission_number = 1
MISSION_NAME = f"missao{mission_number}"

def dir_exists(path):
    os.makedirs(path, exist_ok=True)

# ====================
# Nó ROS2 principal
# ====================

class YOLOMonitor(Node):

    def __init__(self):
        super().__init__('yolo_node')
        
        self.get_logger().info("====================")
        
        self.get_logger().info("INICIANDO YOLO MONITOR")
        
        self.get_logger().info("====================")

        # Declara parâmetros ROS2
        self.get_logger().info("Declarando parâmetros ROS2...")

        self.declare_parameter('model_path', str(MODEL_DIR))
        self.declare_parameter('output_dir', str(OUTPUT_DIR))
        self.declare_parameter('image_topic', '/camera/image_at_waypoint')
        self.declare_parameter('waypoint_topic', '/waypoint_reached')

        # Recupera parâmetros
        self.model_path = self.get_parameter('model_path').value
        self.output_dir = self.get_parameter('output_dir').value
        self.image_topic = self.get_parameter('image_topic').value
        self.waypoint_topic = self.get_parameter('waypoint_topic').value

        # Garante que o diretório de saída exista
        dir_exists(self.output_dir)

        # Cria pasta da missão atual
        self.run_dir = os.path.join(
            self.output_dir, MISSION_NAME
        )
        dir_exists(self.run_dir)
        
        # Arquivo de resultados
        self.results_file = os.path.join( self.run_dir, "results.txt" ) 
        
        # Cria o arquivo inicialmente 
        with open( 
            self.results_file, 'w', encoding='utf-8' 
        ) as file: 
            file.write("RESULTADO DA MISSÃO YOLO\n") 
        
            file.write("====================\n\n") 
            
            file.write(f"Missão: {MISSION_NAME}\n\n")
        
        # Logs de configuração
        self.get_logger().info(f"Model path: {self.model_path}")
        self.get_logger().info(f"Output dir: {self.output_dir}")
        self.get_logger().info(f"Image topic: {self.image_topic}")
        self.get_logger().info( f"Results file: {self.results_file}" ) 
        self.get_logger().info( f"Image topic: {self.image_topic}" ) 
        self.get_logger().info( f"Waypoint topic: {self.waypoint_topic}" )

        # ====================
        # CARREGA MODELO YOLO
        # ====================
        
        try:
            self.model = YOLO(self.model_path)
            self.get_logger().info("Modelo YOLO carregado com sucesso!")
        except Exception as e:
            self.get_logger().error(f"Erro ao carregar modelo YOLO: {e}")
            raise

        # ====================
        # VARIÁVEIS DE CONTROLE
        # ====================
        
        self.total_images = 0       # Total de imagens processadas
        self.total_boxes = 0        # Total de caixas detectadas
        self.current_waypoint = None
        self.mission_finished = False
        self.summary_published = False
        self.processing_lock = Lock()

        # Bridge para conversão de imagem
        self.bridge = CvBridge()
        
        # Guarda os waypoints que já foram processados. 
        # 
        # Isso evita processar novamente o mesmo waypoint 
        # caso mais de uma imagem seja publicada. 
        
        self.processed_waypoints = set()

        # ====================
        # SUBSCRIBER DA IMAGEM
        # ====================
        
        self.image_sub = self.create_subscription(
            Image,
            self.image_topic,
            self.image_callback,
            10
        )
        
        # ====================
        # SUBSCRIBER DO WAYPOINT 
        # ====================
        
        self.waypoint_sub = self.create_subscription( 
            Int32, 
            self.waypoint_topic, 
            self.waypoint_callback, 
            10 
        )

        # ====================
        # SUBSCRIBER DA MISSÃO FINALIZADA
        # ====================
        
        self.mission_sub = self.create_subscription(
            Bool,
            '/mission_finished',
            self.mission_finished_callback,
            10
        )

        # ====================
        # PUBLISHER DO RESUMO DA MISSÃO FINALIZADA
        # ====================
        
        self.summary_pub = self.create_publisher(
            String,
            '/yolo_mission_summary',
            10
        )
        
        self.get_logger().info("YOLO Monitor pronto.")
        
        self.get_logger().info("Aguardando waypoints e imagens...")


    # ====================
    # CALLBACK DO WAYPOINT
    # ====================
    
    def waypoint_callback(self, msg):
        # Recebe o número do waypoint alcançado
        self.current_waypoint = msg.data 
        self.get_logger().info(f"====================" ) 
        
        self.get_logger().info( 
            f"Waypoint alcançado: {self.current_waypoint}" 
        ) 
        
        self.get_logger().info( 
            f"Aguardando imagem do waypoint " f"{self.current_waypoint}..." ) 
        
        self.get_logger().info( f"====================" )

    # ====================
    # CALLBACK DA IMAGEM
    # ====================
    
    def image_callback(self, msg):
        # Chamado quando uma nova imagem chega

        with self.processing_lock:
            self.get_logger().info("\n=== Nova imagem recebida via tópico ===")
            self.get_logger().info("Iniciando processamento YOLO...")

            try:
                # Converte ROS Image -> OpenCV
                cv_image = self.bridge.imgmsg_to_cv2(msg)

                # Garante formato esperado pelo YOLO
                if cv_image.shape[-1] == 4:
                  cv_image = cv2.cvtColor(cv_image, cv2.COLOR_BGRA2BGR)
                self.process_image(cv_image, self.current_waypoint)
            except Exception as e:
                self.get_logger().error(f"Erro ao processar imagem: {e}")

    # =====================
    # PROCESSAMENTO DA IMAGEM
    # ====================

    def process_image(self, cv_image, waypoint):
        # Executa o modelo YOLO na imagem recebida
        cv_image = np.ascontiguousarray(cv_image, dtype=np.uint8)
        results = self.model(cv_image, conf=0.3)

        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        num_boxes = 0

        for result in results:
            # Imagem anotada com caixas
            img_plot = result.plot()

            filename = f"waypoint_{waypoint + 1:02d}_{timestamp}.jpg"
            output_path = os.path.join(self.run_dir, filename)

            if img_plot is not None:
                cv2.imwrite(output_path, img_plot)
            else:
                self.get_logger().warn("Não foi possível gerar imagem anotada.")

            # Conta caixas detectadas
            num_boxes = len(result.boxes)

        # Atualiza contadores globais
        self.total_images += 1
        self.total_boxes += num_boxes
        
        # ====================
        # REGISTRA RESULTADO NO TXT 
        # ====================
        
        self.write_waypoint_result(waypoint, num_boxes)

        # Logs
        self.get_logger().info("Imagem processada com sucesso!")
        self.get_logger().info(f"Waypoint {waypoint + 1}")
        self.get_logger().info(f"- Caixas detectadas: {num_boxes}")
        self.get_logger().info(f"- Arquivo salvo: {filename}")
        self.get_logger().info(f"- Total acumulado caixas: {self.total_boxes}")

    # ====================
    # ESCREVE RESULTADO DO WAYPOINT
    # ====================
    
    def write_waypoint_result(self, waypoint, num_boxes): 
        # Adiciona o resultado do waypoint ao arquivo results.txt
        with open(
            self.results_file, 
            'a', 
            encoding='utf-8' 
        ) as file: 
            file.write( 
                f"Waypoint {waypoint + 1}: " f"{num_boxes} caixas detectadas\n" 
            )
    
    # ====================
    # MISSÃO FINALIZADA
    # ====================
    
    def mission_finished_callback(self, msg):
        if not msg.data or self.mission_finished:
            return

        self.mission_finished = True
        self.get_logger().info("Missão finalizada recebida!")

        # Timer para publicar resumo
        self.get_logger().info("Aguardando 5 segundos para publicar o resumo...")
        
        self.summary_timer = self.create_timer(
            5.0,
            self.publish_summary
        )
    
    # ====================
    # PUBLICA RESUMO
    # ====================
    
    def publish_summary(self):
        if self.summary_published:
            return

        # Cancela timer
        self.summary_timer.cancel()
        self.summary_published = True
        
        # ====================
        # ESCREVE TOTAL NO ARQUIVO
        # ====================
        
        with open( 
            self.results_file, 
            'a', 
            encoding='utf-8' 
        ) as file: 
            file.write("\n") 
            file.write( "========================\n" ) 
            file.write( 
                f"Total de imagens processadas: " f"{self.total_images}\n" 
            ) 
            file.write( f"TOTAL DE CAIXAS: " f"{self.total_boxes}\n" )

        # Cria mensagem ROS2
        summary_msg = String()
        summary_msg.data = (
            f"=== MISSÃO FINALIZADA === "
            f"Total de imagens processadas: {self.total_images} | "
            f"Total de caixas detectadas: {self.total_boxes}"
        )

        # Publica
        self.summary_pub.publish(summary_msg)

        # Logs
        self.get_logger().info("===== RESUMO FINAL YOLO =====")
        self.get_logger().info(f"Total de imagens processadas: {self.total_images}")
        self.get_logger().info(f"Total de caixas detectadas: {self.total_boxes}")
        self.get_logger().info("Resultados salvos em:")
        self.get_logger().info( f"{self.run_dir}" )
        self.get_logger().info( "Resumo publicado em '/yolo_mission_summary'" )

# ====================
# MAIN
# ====================

def main(args=None):
    
    rclpy.init(args=args)

    node = YOLOMonitor()

    time.sleep(0.5)
    
    # ====================
    # INFORMAÇÕES DO MODELO
    # ====================
    
    node.get_logger().info("=== Informações do modelo ===")
    node.model.info()
    node.get_logger().info(f"Classes: {node.model.names}")

    node.get_logger().info("=== Aguardando waypoints e imagens... ===")

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Encerrando por KeyboardInterrupt...")
    finally:
        node.destroy_node()
        rclpy.shutdown()

# ====================
# EXECUÇÃO
# ====================

if __name__ == "__main__":
    main()
