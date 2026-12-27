
# Código para captura e armazenamento de imagens em waypoints utilizando ROS2
#
# Funcionamento:
#
# - Recebe imagens via tópico ROS2 (/camera/color/image_raw)
# - Recebe o waypoint alcançado via (/waypoint_reached)
# - Aguarda 3 segundos após o recebimento do waypoint
# - Captura a última imagem recebida pela câmera
# - Salva as imagens na pasta captured_images/missao[N]/
# - Identifica as imagens pelo número do waypoint e timestamp
# - Publica a imagem capturada no tópico ROS2 (/camera/image_at_waypoint)

# Importação das bibliotecas
import rclpy # Biblioteca Python para interagir com o ROS2
from rclpy.node import Node # Importa estrutura Nó ROS2

from sensor_msgs.msg import Image # Importa tipo de mensagem Image
from std_msgs.msg import Int32

from cv_bridge import CvBridge, CvBridgeError # Importa ponte para converter imagens ROS em imagens OpenCV
import cv2 # Importa OpenCV
import os # Importa biblioteca para manipular diretórios
from datetime import datetime # Importa datetime para timestamps

# ====================
# NÓ ROS2 PRINCIPAL
# ====================

class ImageSaver(Node):

	def __init__(self):

		super().__init__('limo_image_saver')
  	
   		# Número da missão
		mission_number = 1

		# Diretório base para salvar as imagens
		base_image_dir = os.path.expanduser(
        	'~/carolina_ros2_ws/src/limo_image_saver/limo_image_saver/captured_images'
    	)

		# Diretório específico da missão
		self.image_save_dir = os.path.join(
			base_image_dir,
			f'missao{mission_number}'
		)

		# Cria o diretório caso ainda não exista
		os.makedirs(self.image_save_dir, exist_ok=True)

		# Instancia a ponte CvBridge para conversão da imagem
		self.bridge = CvBridge()

		# Variável para armazenar a última imagem recebida para contabilização de tempo
		self.last_image = None

		# ====================
		# SUBSCRIBER DA CÂMERA
		# ====================

		image_topic = '/camera/color/image_raw'
		# Define profundidade do histórico (depth = 10)
		qos = 10
		# Cria a subscrição
		self.create_subscription(
			Image, 
			image_topic, 
			self.image_callback, 
			qos
		)

		# ====================
		# SUBSCRIBER DO WAYPOINT
		# ====================

		waypoint_topic = '/waypoint_reached'
		self.create_subscription(
			Int32,
			waypoint_topic,
			self.waypoint_callback,
			10
		)

		# ====================
		# PUBLISHER DA IMAGEM
		# ====================

		self.image_pub = self.create_publisher(
			Image,
			'/camera/image_at_waypoint',
			10
		)

		# Variáveis de estado
		self.pending_waypoint = None
		self.save_timer = None

		# Logs para mostrar as configurações do nó
		self.get_logger().info(f"Salvando imagens em {self.image_save_dir}")
		self.get_logger().info(f"Escutando camera em {image_topic}")
		self.get_logger().info(f"Escutando waypoints em {waypoint_topic}")
		self.get_logger().info("Publicando imagens em /camera/image_at_waypoint")
		
	# ====================
	# CALLBACK DA IMAGEM
	# ====================

	# Função que faz a conversão da imagem toda vez que chega uma mensagem sensor_msgs/Image
	def image_callback(self, msg: Image):
		try:
			# Tenta converter a mensagem msg em um array do OpenCV com encoding bgr8 (imagens coloridas)
			cv_image = self.bridge.imgmsg_to_cv2(
				msg, 
				desired_encoding='bgr8'
			)

			# Armazena a imagem recebida como última
			self.last_image = cv_image

		except CvBridgeError as e:
			# Caso não dê certo, captura o erro
			self.get_logger().error(f"cv_bridge error: {e}")
	
	# ====================
	# CALLBACK DO WAYPOINT
	# ====================

	def waypoint_callback(self, msg: Int32):
		idx = msg.data
		self.get_logger().info(
        	f"Waypoint {idx} recebido! Aguardando 3 segundos para tirar a foto"
    	)
		
		self.pending_waypoint = idx
		
		# Evita criar vários timers se vários waypoints chegarem
		if self.save_timer is not None:
			self.save_timer.cancel()
			
		# Cria timer one-shot (vamos cancelar após executar)
		self.save_timer = self.create_timer(3.0, self.save_image_callback)

	# ====================
	# SALVA IMAGEM DO WAYPOINT
	# ====================

	def save_image_callback(self):
		# Cancela o timer para não repetir
		self.save_timer.cancel()
		self.save_timer = None
		
		if self.last_image is None:
			self.get_logger().warning(
            	"Timer expirou, mas nenhuma imagem disponível para salvar."
        	)
			return
		
		idx = self.pending_waypoint
		cv_image = self.last_image.copy()  # garante imagem correta
		self.pending_waypoint = None
		
		timestamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
		filename = os.path.join(
        	self.image_save_dir,
        	f"img_{idx}_{timestamp}.jpg"
    	)

    	# Garante uint8
		if cv_image.dtype != 'uint8':
			try:
				cv_image = cv_image.astype('uint8')
			except Exception as e:
				self.get_logger().error(
					f"Erro ao converter imagem para uint8: {e}"
				)
				return
		
		# Salva a imagem no disco
		success = cv2.imwrite(filename, cv_image)
		if success:
			self.get_logger().info(
            	f"Imagem salva no waypoint {idx}: {filename}"
        	)
		else:
			self.get_logger().error(
            	f"Falha ao salvar imagem: {filename}"
        	)
			return
		
		# Publica imagem no tópico ROS2
		try:
			image_msg = self.bridge.cv2_to_imgmsg(
				cv_image,
				encoding='bgr8'
			)

			# Header para ajudar na sincronização
			image_msg.header.stamp = self.get_clock().now().to_msg()
			image_msg.header.frame_id = 'camera_link'

			self.image_pub.publish(image_msg)

			self.get_logger().info(
				f"Imagem publicada em /camera/image_at_waypoint (waypoint {idx})"
			)
			
		except CvBridgeError as e:
			self.get_logger().error(
				f"Erro ao publicar imagem: {e}"
			)

# ====================
# MAIN
# ====================

def main(args = None):
	# Inicializa a camada ROS2
	rclpy.init()
	# Instancia o nó da classe ImageSaver()
	node = ImageSaver()
	
	try:
		# Mantém o nó vivo recebendo callbacks até que o processo seja interrompido
		rclpy.spin(node)
	except KeyboardInterrupt:
		# Caso haja interrupção, para de executar
		pass
		# Nó é destruído
	node.destroy_node()
	# Desliga a comunicação do ROS 2
	rclpy.shutdown()

# ====================
# EXECUÇÃO
# ====================

if __name__ == '__main__':
	main()