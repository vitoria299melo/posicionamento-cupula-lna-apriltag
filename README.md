# Posicionamento Óptico Absoluto de Cúpula Astronômica (AprilTag 36h10)

Repositório dos códigos desenvolvidos para a validação em bancada do projeto da disciplina **ECAEXT01 (UNIFEI)** em parceria com o **Laboratório Nacional de Astrofísica (LNA)**.

A bancada utiliza a microplaca **Seeed Studio XIAO ESP32-S3 Sense** (câmera OV2640 integrada e display OLED) transmitindo quadros JPEG via USB Serial a `2.000.000 bps` para uma Interface Homem-Máquina (IHM) em Python/OpenCV.

## Arquivos do Projeto

| Arquivo | Linguagem | Descrição |
| :--- | :--- | :--- |
| `camera_tags_turbo.ino` | C++ (Arduino/ESP32) | Firmware da XIAO ESP32-S3 Sense para captura JPEG (7 resoluções, de 96×96 a 1600×1200), envio serial sem fragmentação e atualização do OLED no Core 0 via FreeRTOS. |
| `gerar_folhas_tags_a4.py` | Python | Gerador automático de folhas A4 em escala 1:1 (PDF vetorial e PNG 300 DPI) com tiras AprilTag 36h10, permutação modular e aba de cola hachurada com compensação de emenda. |
| `ihm_cupula_turbo_2.py` | Python | IHM Full HD (1920×1080) multithread de baixa latência, detector single-pass, Filtro de Kalman Circular, datalogger CSV assíncrono e **Simulador de Hardware Raspberry Pi**. |
| `ihm_cupula_pro_2.py` | Python | IHM Full HD multithread voltada a condições adversas de iluminação, com refinamento subpixel, 6 estágios de pré-processamento (CLAHE, gama e mediana) e janela PiP do filtro ativo. |

## Como Executar os Scripts Python

### 1. Instalar dependências
```bash
pip install opencv-contrib-python numpy pyserial pillow reportlab
```

### 2. Gerar as folhas de tags para impressão
```bash
python gerar_folhas_tags_a4.py
```

### 3. Executar a IHM de monitoramento
Conecte a XIAO ESP32-S3 Sense ao computador, verifique a porta serial no Gerenciador de Dispositivos (padrão no código: `PORT = "COM6"`) e execute a versão desejada:

```bash
python ihm_cupula_turbo_2.py
```

ou

```bash
python ihm_cupula_pro_2.py
```

### Principais Atalhos na IHM
* **`1` a `7`:** Altera a resolução da câmera dinamicamente (`96×96` até `1600×1200`)
* **`TAB`:** Alterna entre vista 360° completa e setor ampliado (`-2°` a `+15°`)
* **`R`:** Inicia/para a gravação de telemetria em arquivo `.csv`
* **`SPACE`:** Pausa/retoma o processamento
* **`P`:** Ativa/desativa o Modo Simulador RPi (versão Turbo) ou a janela PiP (versão Pro)
* **`F`:** Alterna entre refinamento rápido e subpixel (versão Turbo)
* **`M` / `T`:** Move para monitor estendido (projetor) / alterna tela cheia
* **`Q` ou `ESC`:** Encerra a aplicação

## Compilação do Firmware (`camera_tags_turbo.ino`)
* **Placa:** `XIAO_ESP32S3` (com PSRAM OPI habilitada na Arduino IDE)
* **Biblioteca adicional:** `U8g2` (para controle do display OLED SSD1306 72×40 via I2C)
* **Velocidade Serial:** `2000000 bps`
