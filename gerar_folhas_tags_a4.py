"""
==============================================================================
gerar_folhas_tags_a4.py — Gerador Automático de Folhas A4 de AprilTags (36h10)
==============================================================================
Gera tiras VERTICAIS na folha A4 (210 x 297 mm, modo Retrato) para fita da cúpula:
  - Tiras verticais na folha A4 em colunas lado a lado (máximo aproveitamento).
  - Quando cortadas, as tiras são unidas e posicionadas na HORIZONTAL ao redor da cúpula.
  - Em cima da tag: id = "x" (ex: id = "3").
  - Em baixo da tag: o grau da tag (ex: 3° ou 3.5°).
  - Distância entre tags = tamanho da própria tag (espaçamento 1:1 exato).
  - Margem de corte = exatamente 5.0 mm em cada lado (largura da tira = tag + 10 mm).
  - Área de cola: HACHURADA cobrindo TODA a largura da tira (de corte a corte).
  - Cálculo matemático exato da sobreposição de cola:
      * Aba de cola hachurada na ponta inicial da tira (topo da coluna).
      * Linha de alinhamento para sobreposição do corte da tira anterior.
      * Reserva geométrica calculada (G_tail + G_head = tamanho_tag): ao colar uma tira
        sobre a outra na linha de alinhamento, a distância entre a última tag de uma tira
        e a primeira tag da próxima tira é RIGOROSAMENTE IDÊNTICA ao espaçamento normal (T)!
        (Elimina o defeito de tags encostadas com espaço zero).
  - Permite escolher o "primeiro" ID (ex: começar em 3, 4, 5...).
  - Exportação:
      1. PDF vetorial em escala 1:1 real (folhas_apriltags_a4_escala_real.pdf).
      2. Imagens PNG das folhas A4 em 300 DPI (alta definição de impressão).
      3. Imagens PNG de cada tira individual (horizontal e vertical).
==============================================================================
"""

import os
import sys
import math
import argparse

# Configura stdout/stderr para UTF-8 no Windows
try:
    if sys.stdout.encoding.lower() != "utf-8":
        sys.stdout.reconfigure(encoding="utf-8")
    if sys.stderr.encoding.lower() != "utf-8":
        sys.stderr.reconfigure(encoding="utf-8")
except Exception:
    pass

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

try:
    from reportlab.lib.pagesizes import A4
    from reportlab.pdfgen import canvas as pdf_canvas
    from reportlab.lib.units import mm as rl_mm
    from reportlab.lib import colors
    REPORTLAB_DISPONIVEL = True
except ImportError:
    REPORTLAB_DISPONIVEL = False

# ==============================================================================
# CONSTANTES E DIMENSÕES PADRÃO A4 (RETRATO / PORTRAIT: 210 x 297 mm)
# ==============================================================================
DPI_PADRAO = 300
A4_LARGURA_MM = 210.0   # Folha em Retrato (Vertical)
A4_ALTURA_MM = 297.0

# ==============================================================================
# CONFIGURAÇÕES DEFINIDAS NO CÓDIGO (NÃO PERGUNTADAS NO PROMPT)
# ==============================================================================
# Espaço entre a AprilTag e as bordas de corte laterais (em milímetros):
ESPACO_TAG_BORDA_MM = 5.0

# Configurações da Permutação Matemática da Cúpula:
USAR_PERMUTACAO = True       # True para gerar IDs com base na permutação k; False para IDs sequenciais
TOTAL_TAGS_CUPULA = 720      # Quantidade total de tags para 360° da cúpula (ex: 720 ou 360)
K_PERMUTACAO = 241           # Constante k da permutação (deve ser coprimo com TOTAL_TAGS_CUPULA)

# Passo em graus da cúpula (360 / TOTAL_TAGS_CUPULA: 0.5° para 720; 1.0° para 360):
PASSO_GRAU_CUPULA = 360.0 / float(TOTAL_TAGS_CUPULA)

# Inverso modular calculado automaticamente: (K_PERMUTACAO * K_INV) % TOTAL_TAGS_CUPULA == 1
# Ex: para 720 e k=241 => K_INV = 481 | para 360 e k=241 => K_INV = 121
def _calcular_k_inv(k, total):
    mdc = math.gcd(k, total)
    if mdc != 1:
        raise ValueError(
            f"K_PERMUTACAO ({k}) e TOTAL_TAGS_CUPULA ({total}) não são coprimos! MDC={mdc}."
        )
    return pow(k, -1, total)

K_INV = _calcular_k_inv(K_PERMUTACAO, TOTAL_TAGS_CUPULA)

# Dicionário AprilTag garantido: 36h10
DIC_APRILTAG = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h10)


def mm_para_px(mm, dpi=DPI_PADRAO):
    """Converte milímetros para pixels na resolução especificada."""
    return int(round(mm * (dpi / 25.4)))


def gerar_matriz_apriltag(tag_id, resolucao_px=600):
    """Gera a matriz da AprilTag 36h10 em alta definição sem artefatos."""
    tag_mat = cv2.aruco.generateImageMarker(DIC_APRILTAG, int(tag_id), resolucao_px)
    return Image.fromarray(tag_mat).convert("RGB")


def obter_fonte(tamanho_px, negrito=False):
    """Carrega fonte TrueType do Windows/Linux com fallback robusto."""
    caminhos = [
        "arialbd.ttf" if negrito else "arial.ttf",
        "C:\\Windows\\Fonts\\arialbd.ttf" if negrito else "C:\\Windows\\Fonts\\arial.ttf",
        "C:\\Windows\\Fonts\\segoeuib.ttf" if negrito else "C:\\Windows\\Fonts\\segoeui.ttf",
        "DejaVuSans-Bold.ttf" if negrito else "DejaVuSans.ttf",
    ]
    for c in caminhos:
        try:
            return ImageFont.truetype(c, tamanho_px)
        except Exception:
            continue
    return ImageFont.load_default()


def desenhar_linha_pontilhada(draw, p1, p2, cor=(0, 0, 0), largura=1, dot=4, gap=6):
    """Desenha linha pontilhada fina para guias de corte externas economizando tinta."""
    x1, y1 = p1
    x2, y2 = p2
    dist = math.hypot(x2 - x1, y2 - y1)
    if dist == 0:
        return
    dx = (x2 - x1) / dist
    dy = (y2 - y1) / dist
    curr = 0.0
    while curr < dist:
        fim = min(curr + dot, dist)
        xa = int(round(x1 + dx * curr))
        ya = int(round(y1 + dy * curr))
        xb = int(round(x1 + dx * fim))
        yb = int(round(y1 + dy * fim))
        draw.line([(xa, ya), (xb, yb)], fill=cor, width=largura)
        curr += dot + gap


def desenhar_retangulo_pontilhado(draw, p1, p2, cor=(0, 0, 0), largura=1, dot=4, gap=6):
    """Desenha o retângulo externo pontilhado de corte de uma tira para economizar tinta."""
    x1, y1 = p1
    x2, y2 = p2
    desenhar_linha_pontilhada(draw, (x1, y1), (x2, y1), cor=cor, largura=largura, dot=dot, gap=gap)
    desenhar_linha_pontilhada(draw, (x2, y1), (x2, y2), cor=cor, largura=largura, dot=dot, gap=gap)
    desenhar_linha_pontilhada(draw, (x2, y2), (x1, y2), cor=cor, largura=largura, dot=dot, gap=gap)
    desenhar_linha_pontilhada(draw, (x1, y2), (x1, y1), cor=cor, largura=largura, dot=dot, gap=gap)


def desenhar_hachura_retangulo(draw, x1, y1, x2, y2, passo=16, cor=(150, 150, 150), largura=2):
    """
    Desenha hachurado diagonal uniforme cobrindo todo o retângulo de cola.
    """
    w = int(x2 - x1)
    h = int(y2 - y1)
    if w <= 0 or h <= 0:
        return

    # Desenha linhas diagonais a 45 graus
    # Para cobrir todo o retângulo de (x1, y1) a (x2, y2)
    soma_max = w + h
    for offset in range(0, soma_max + passo, passo):
        # Linha de (x1 + offset, y1) até (x1, y1 + offset) recortada no retângulo
        # Ponto A no topo ou direita
        # Ponto B na esquerda ou base
        # Usamos parametrização simples:
        # y - y1 = - (x - x1) + offset => x + y = x1 + y1 + offset
        # Vamos achar interseção com as bordas:
        c = x1 + y1 + offset
        pts = []
        # Topo: y = y1 => x = c - y1
        if x1 <= c - y1 <= x2:
            pts.append((c - y1, y1))
        # Esquerda: x = x1 => y = c - x1
        if y1 <= c - x1 <= y2:
            pts.append((x1, c - x1))
        # Base: y = y2 => x = c - y2
        if x1 <= c - y2 <= x2:
            pts.append((c - y2, y2))
        # Direita: x = x2 => y = c - x2
        if y1 <= c - x2 <= y2:
            pts.append((x2, c - x2))
        
        # Remove duplicados mantendo ordem
        unicos = []
        for p in pts:
            if not any(math.isclose(p[0], u[0], abs_tol=1) and math.isclose(p[1], u[1], abs_tol=1) for u in unicos):
                unicos.append(p)
        if len(unicos) == 2:
            draw.line([(int(round(unicos[0][0])), int(round(unicos[0][1]))),
                       (int(round(unicos[1][0])), int(round(unicos[1][1])))],
                      fill=cor, width=largura)


# ==============================================================================
# CÁLCULO AUTOMÁTICO DE GEOMETRIA (TIRAS VERTICAIS NA FOLHA A4)
# ==============================================================================
def calcular_geometria_vertical(tamanho_tag_mm, qtd_tags, usar_permutacao=USAR_PERMUTACAO):
    """
    Calcula automaticamente a disposição das tiras VERTICAIS na folha A4 (210 x 297 mm):
    
    1. Largura da tira:
       W_tira = tamanho_tag + 2 * MARGEM_CORTE_MM (5mm esquerda, 5mm direita).
       Ex: para tag de 40mm => tira de 50mm de largura.
       
    2. Quantidade de tiras por folha A4:
       Cabem N_tiras = floor((210 - 2 * margem_min) / W_tira).
       Ex: para 50mm => cabem 4 tiras por folha com margem lateral de 5mm.

    3. Altura de cada tira e capacidade de tags por tira:
       Altura útil da folha A4 (297 mm): com margens de 8mm no topo e base => 281 mm.
       
       Estrutura da tira (do topo até a base):
         - Linha de corte superior (y = 0)
         - Aba de cola HACHURADA de largura total: altura H_aba = min(20mm, T/2)
         - Linha de alinhamento do corte da tira anterior: y = H_aba
         - Gap inicial (Head): G_head = T / 2
         - Tag 1: altura T
         - Gap interno: T
         - Tag 2: altura T ...
         - Tag N: altura T
         - Gap final (Tail): G_tail = T / 2
         - Linha de corte inferior: y = H_tira
         
       Altura total da tira:
         H_tira = H_aba + G_head + n*T + (n-1)*T + G_tail = H_aba + 2*n*T
         
       Teorema da Emenda Perfeita (Distância Rigorosa = T):
         Ao colar a Tira A sobre a Tira B:
           * O corte inferior da Tira A é posicionado exatamente sobre a Linha de Alinhamento da Tira B.
           * A cauda da Tira A (G_tail = T/2) cobre a aba hachurada da Tira B (pois G_tail >= H_aba).
           * Distância da última tag da Tira A até o corte = G_tail = T/2.
           * Distância do corte (linha de alinhamento) até a primeira tag da Tira B = G_head = T/2.
           * DISTÂNCIA TOTAL ENTRE AS TAGS NA EMENDA = T/2 + T/2 = T (Exatamente igual ao espaçamento interno!).
    """
    T = float(tamanho_tag_mm)
    largura_tira_mm = T + 2 * ESPACO_TAG_BORDA_MM
    
    # Margem mínima da página A4
    margem_pagina_x_min = 5.0
    margem_pagina_y_min = 8.0
    
    # Quantidade de tiras (colunas) na largura de 210 mm
    largura_util_a4 = A4_LARGURA_MM - 2 * margem_pagina_x_min
    tiras_por_folha = max(1, int(largura_util_a4 // largura_tira_mm))
    
    # Centraliza as colunas na folha
    largura_total_colunas = tiras_por_folha * largura_tira_mm
    margem_pagina_x = (A4_LARGURA_MM - 210.0 + (A4_LARGURA_MM - largura_total_colunas)) / 2.0
    if margem_pagina_x < margem_pagina_x_min:
        margem_pagina_x = margem_pagina_x_min

    # Dimensões da aba de cola e gaps de emenda
    h_aba_cola_mm = min(20.0, max(12.0, T / 2.0))
    g_head_mm = T / 2.0
    g_tail_mm = T / 2.0
    
    # Altura útil da folha para a tira (reserva pelo menos 16mm no total entre topo e base)
    altura_util_a4 = A4_ALTURA_MM - 2 * margem_pagina_y_min
    
    # n tags necessitam de: H_aba + 2 * n * T <= altura_util_a4
    tags_por_tira = max(1, int((altura_util_a4 - h_aba_cola_mm) // (2.0 * T)))
    
    # Altura real da tira
    altura_tira_mm = h_aba_cola_mm + 2.0 * tags_por_tira * T

    # Distribuição inteligente das margens verticais:
    # A base precisa de pelo menos 5.0 mm.
    # O topo precisa de pelo menos 11.5 mm para acomodar o cabeçalho e os rótulos sem sobreposição.
    espaco_vertical_sobra = A4_ALTURA_MM - altura_tira_mm
    margem_base_mm = 5.0
    margem_topo_mm = espaco_vertical_sobra - margem_base_mm
    
    if margem_topo_mm > 16.0:
        # Quando há bastante folga (ex: tags de 40mm ou menores), distribui com equilíbrio
        excesso = margem_topo_mm - 16.0
        margem_base_mm += excesso * 0.4
        margem_topo_mm = A4_ALTURA_MM - altura_tira_mm - margem_base_mm

    margem_pagina_y = margem_topo_mm

    # Total de tiras necessárias para cobrir qtd_tags
    total_tiras = math.ceil(qtd_tags / tags_por_tira)
    total_folhas = math.ceil(total_tiras / tiras_por_folha)

    return {
        "tamanho_tag_mm": T,
        "largura_tira_mm": largura_tira_mm,
        "altura_tira_mm": altura_tira_mm,
        "h_aba_cola_mm": h_aba_cola_mm,
        "g_head_mm": g_head_mm,
        "g_tail_mm": g_tail_mm,
        "distancia_entre_tags_mm": T,
        "tiras_por_folha": tiras_por_folha,
        "tags_por_tira": tags_por_tira,
        "total_tiras": total_tiras,
        "total_folhas": total_folhas,
        "margem_pagina_x": margem_pagina_x,
        "margem_pagina_y": margem_pagina_y,
        "margem_topo_mm": margem_topo_mm,
        "margem_base_mm": margem_base_mm,
        "usar_permutacao": usar_permutacao,
        "k_permutacao": K_PERMUTACAO,
        "k_inv": K_INV,
        "total_tags_cupula": TOTAL_TAGS_CUPULA,
        "passo_grau_cupula": PASSO_GRAU_CUPULA,
    }


# ==============================================================================
# RENDERIZADOR PIL: UMA TIRA VERTICAL INDIVIDUAL
# ==============================================================================
def renderizar_tira_vertical_pil(tags_info, geom, indice_tira, dpi=DPI_PADRAO):
    """
    Renderiza uma única tira vertical em PIL com máxima fidelidade e linhas de corte.
    
    tags_info: lista de dicts com {'id': int, 'grau': float}
    geom: dicionário retornado por calcular_geometria_vertical
    """
    T_mm = geom["tamanho_tag_mm"]
    W_mm = geom["largura_tira_mm"]
    H_mm = geom["altura_tira_mm"]
    H_aba_mm = geom["h_aba_cola_mm"]
    G_head_mm = geom["g_head_mm"]
    
    W_px = mm_para_px(W_mm, dpi)
    H_px = mm_para_px(H_mm, dpi)
    T_px = mm_para_px(T_mm, dpi)
    H_aba_px = mm_para_px(H_aba_mm, dpi)
    G_head_px = mm_para_px(G_head_mm, dpi)
    M_corte_px = mm_para_px(ESPACO_TAG_BORDA_MM, dpi)

    # Imagem branca de fundo da tira
    img_tira = Image.new("RGB", (W_px, H_px), (255, 255, 255))
    draw = ImageDraw.Draw(img_tira)

    # 1. ABA DE COLA HACHURADA NO TOPO (Cobrir toda a largura da tira)
    # Totalmente limpa: apenas hachura diagonal, sem nenhum texto escrito dentro
    desenhar_hachura_retangulo(draw, 0, 0, W_px, H_aba_px, passo=mm_para_px(2.5, dpi),
                               cor=(100, 100, 100), largura=2)

    # 2. LINHA DE ALINHAMENTO DO CORTE DA TIRA ANTERIOR
    # Fica exatamente no final da aba de cola (y = H_aba_px) em preto, sem texto embaixo
    draw.line([(0, H_aba_px), (W_px, H_aba_px)], fill=(0, 0, 0), width=2)

    # 3. TAGS AO LONGO DA TIRA VERTICAL
    # Para uso HORIZONTAL na cúpula:
    # Quando a tira vertical for girada 90° anti-horário para ficar horizontal:
    # - O lado DIREITO da tira vertical se torna o TOPO da fita horizontal (onde vai o id = "x").
    # - O lado ESQUERDO da tira vertical se torna a BASE da fita horizontal (onde vai o grau).
    # - As tags e textos são orientados para que fiquem perfeitamente eretos na horizontal!
    
    fonte_id = obter_fonte(mm_para_px(3.2, dpi), negrito=True)
    fonte_grau = obter_fonte(mm_para_px(3.2, dpi), negrito=True)

    y_cursor_mm = H_aba_mm + G_head_mm
    
    for tag in tags_info:
        tag_id = tag["id"]
        grau = tag["grau"]
        grau_str = f"{int(grau)}°" if abs(grau - int(grau)) < 1e-4 else f"{grau:.1f}°"
        texto_id = f'id = "{tag_id}"'

        # Posição Y da tag na tira
        y_tag_px = mm_para_px(y_cursor_mm, dpi)
        # Tag é centralizada na largura da tira (M_corte = 5mm de cada lado)
        x_tag_px = M_corte_px

        # Gera matriz da AprilTag
        tag_img = gerar_matriz_apriltag(tag_id, resolucao_px=T_px)
        
        # Rotaciona a AprilTag em 270° (para que ao girar a tira 90° para a horizontal,
        # a tag fique perfeitamente na orientação canônica ereta)
        tag_img_rot = tag_img.rotate(270, expand=False)
        img_tira.paste(tag_img_rot, (x_tag_px, y_tag_px))

        # Contorno fino da tag
        draw.rectangle([(x_tag_px, y_tag_px), (x_tag_px + T_px - 1, y_tag_px + T_px - 1)],
                       outline=(200, 200, 200), width=1)

        # ----------------------------------------------------------------------
        # Textos nas margens laterais de 5 mm:
        # Lado direito (5 mm) => Virará o TOPO da fita: texto id = "x"
        # Lado esquerdo (5 mm) => Virará a BASE da fita: texto grau
        # ----------------------------------------------------------------------
        # Renderiza texto id = "x" rotacionado 270°
        img_txt_id = Image.new("RGBA", (T_px, M_corte_px), (255, 255, 255, 0))
        d_tid = ImageDraw.Draw(img_txt_id)
        bbox_id = d_tid.textbbox((0, 0), texto_id, font=fonte_id)
        tw_id = bbox_id[2] - bbox_id[0]
        th_id = bbox_id[3] - bbox_id[1]
        d_tid.text(((T_px - tw_id) // 2, (M_corte_px - th_id) // 2), texto_id, fill=(0, 0, 0), font=fonte_id)
        img_txt_id_rot = img_txt_id.rotate(270, expand=True)
        # Cola na margem direita
        x_id_px = x_tag_px + T_px + (M_corte_px - img_txt_id_rot.width) // 2
        y_id_px = y_tag_px
        img_tira.paste(img_txt_id_rot, (x_id_px, y_id_px), img_txt_id_rot)

        # Renderiza texto grau rotacionado 270°
        img_txt_grau = Image.new("RGBA", (T_px, M_corte_px), (255, 255, 255, 0))
        d_tgrau = ImageDraw.Draw(img_txt_grau)
        bbox_g = d_tgrau.textbbox((0, 0), grau_str, font=fonte_grau)
        tw_g = bbox_g[2] - bbox_g[0]
        th_g = bbox_g[3] - bbox_g[1]
        d_tgrau.text(((T_px - tw_g) // 2, (M_corte_px - th_g) // 2), grau_str, fill=(0, 0, 0), font=fonte_grau)
        img_txt_grau_rot = img_txt_grau.rotate(270, expand=True)
        # Cola na margem esquerda
        x_g_px = (M_corte_px - img_txt_grau_rot.width) // 2
        y_g_px = y_tag_px
        img_tira.paste(img_txt_grau_rot, (x_g_px, y_g_px), img_txt_grau_rot)

        # Avança para a próxima tag (altura T + espaçamento T = 2 * T)
        y_cursor_mm += 2.0 * T_mm

    # 4. PARTE DE BAIXO DA TIRA: APENAS A INDICAÇÃO DA TIRA (ex: 01, 02)
    fonte_num_tira = obter_fonte(mm_para_px(3.5, dpi), negrito=True)
    texto_num = f"{indice_tira + 1:02d}"
    bbox_n = draw.textbbox((0, 0), texto_num, font=fonte_num_tira)
    tw_n = bbox_n[2] - bbox_n[0]
    th_n = bbox_n[3] - bbox_n[1]
    y_num_px = H_px - th_n - mm_para_px(2.5, dpi)
    draw.text(((W_px - tw_n) // 2, y_num_px), texto_num, fill=(0, 0, 0), font=fonte_num_tira)

    # Contorno externo PONTILHADO de corte da tira (economiza tinta e facilita corte)
    desenhar_retangulo_pontilhado(draw, (0, 0), (W_px - 1, H_px - 1), cor=(0, 0, 0), largura=1, dot=4, gap=6)

    return img_tira


# ==============================================================================
# RENDERIZADOR PIL: FOLHA A4 COMPLETA (300 DPI)
# ==============================================================================
def renderizar_folha_a4_pil(lista_tiras_info, geom, num_pagina, total_paginas, dpi=DPI_PADRAO):
    """
    Renderiza uma página inteira A4 (210 x 297 mm) em modo Retrato em 300 DPI,
    organizando as tiras verticais em colunas paralelas com linhas de corte e cabeçalho.
    """
    W_a4_px = mm_para_px(A4_LARGURA_MM, dpi)
    H_a4_px = mm_para_px(A4_ALTURA_MM, dpi)
    
    img_a4 = Image.new("RGB", (W_a4_px, H_a4_px), (255, 255, 255))
    draw = ImageDraw.Draw(img_a4)

    # 1. Cabeçalho da Folha A4
    if num_pagina == 1:
        # Cabeçalho completo com especificações APENAS na Página 1
        fonte_cabecalho = obter_fonte(mm_para_px(2.6, dpi), negrito=True)
        fonte_sub = obter_fonte(mm_para_px(1.8, dpi), negrito=False)
        
        txt_titulo = f"FOLHA DE APRILTAGS 36h10 PARA CÚPULA — PÁGINA 1/{total_paginas} (ESCALA 1:1 REAL)"
        txt_perm = (f"Permutação: ATIVA (k={K_PERMUTACAO}, N={TOTAL_TAGS_CUPULA}, k_inv={K_INV}, passo={PASSO_GRAU_CUPULA:.2f}°)"
                    if geom.get("usar_permutacao") else "Permutação: DESATIVADA")
        txt_desc = (f"Tag: {geom['tamanho_tag_mm']:.0f}x{geom['tamanho_tag_mm']:.0f} mm | "
                    f"Espaçamento: {geom['distancia_entre_tags_mm']:.0f} mm | "
                    f"Espaço tag-borda: {ESPACO_TAG_BORDA_MM:.1f} mm | "
                    f"{txt_perm}")
        
        y_tit_px = mm_para_px(1.5, dpi)
        x_tit_px = mm_para_px(geom["margem_pagina_x"], dpi)
        draw.text((x_tit_px, y_tit_px), txt_titulo, fill=(20, 20, 20), font=fonte_cabecalho)
        b_tit = draw.textbbox((x_tit_px, y_tit_px), txt_titulo, font=fonte_cabecalho)
        y_sub_px = b_tit[3] + mm_para_px(0.8, dpi)
        draw.text((x_tit_px, y_sub_px), txt_desc, fill=(80, 80, 80), font=fonte_sub)
    else:
        # Nas páginas seguintes (2 a N): APENAS o número da página no topo
        fonte_pag = obter_fonte(mm_para_px(2.6, dpi), negrito=True)
        txt_pag = f"PÁGINA {num_pagina}/{total_paginas}"
        bbox_p = draw.textbbox((0, 0), txt_pag, font=fonte_pag)
        tw_p = bbox_p[2] - bbox_p[0]
        x_pag_px = W_a4_px - mm_para_px(geom["margem_pagina_x"], dpi) - tw_p
        y_pag_px = mm_para_px(2.0, dpi)
        draw.text((x_pag_px, y_pag_px), txt_pag, fill=(90, 90, 90), font=fonte_pag)

    # 2. Posiciona cada tira vertical como uma coluna
    W_tira_px = mm_para_px(geom["largura_tira_mm"], dpi)
    H_tira_px = mm_para_px(geom["altura_tira_mm"], dpi)
    y_topo_px = mm_para_px(geom["margem_topo_mm"], dpi)
    fonte_col = obter_fonte(mm_para_px(1.9, dpi), negrito=True)

    for col_idx, (tira_idx, tags_da_tira) in enumerate(lista_tiras_info):
        x_col_mm = geom["margem_pagina_x"] + col_idx * geom["largura_tira_mm"]
        x_col_px = mm_para_px(x_col_mm, dpi)

        # Gera a imagem da tira vertical (com bordas externas pontilhadas)
        img_tira = renderizar_tira_vertical_pil(tags_da_tira, geom, tira_idx, dpi=dpi)
        img_a4.paste(img_tira, (x_col_px, y_topo_px))

        # Rótulo acima da tira (centralizado e ajustado para jamais invadir colunas vizinhas)
        texto_label = f"TIRA {tira_idx + 1:02d}"
        texto_completo = f"TIRA {tira_idx + 1:02d} ({tags_da_tira[0]['grau']:.1f}° a {tags_da_tira[-1]['grau']:.1f}°)"
        
        bbox_comp = draw.textbbox((0, 0), texto_completo, font=fonte_col)
        w_comp = bbox_comp[2] - bbox_comp[0]
        if w_comp <= W_tira_px - mm_para_px(4.0, dpi):
            texto_final = texto_completo
        else:
            texto_comp2 = f"TIRA {tira_idx + 1:02d} ({tags_da_tira[0]['grau']:.0f}°-{tags_da_tira[-1]['grau']:.0f}°)"
            bbox_c2 = draw.textbbox((0, 0), texto_comp2, font=fonte_col)
            if (bbox_c2[2] - bbox_c2[0]) <= W_tira_px - mm_para_px(4.0, dpi):
                texto_final = texto_comp2
            else:
                texto_final = texto_label
        
        bbox_f = draw.textbbox((0, 0), texto_final, font=fonte_col)
        wf = bbox_f[2] - bbox_f[0]
        hf = bbox_f[3] - bbox_f[1]
        x_lbl_px = x_col_px + (W_tira_px - wf) // 2
        y_lbl_px = y_topo_px - hf - mm_para_px(0.8, dpi)
        draw.text((x_lbl_px, y_lbl_px), texto_final, fill=(100, 100, 100), font=fonte_col)

    # 3. Rodapé da página (apenas na página 1)
    if num_pagina == 1:
        fonte_rodape = obter_fonte(mm_para_px(2.0, dpi), negrito=False)
        txt_rodape = "Instruções: Recorte as colunas nas linhas pontilhadas. Passe cola na área hachurada e sobreponha o corte da tira anterior na linha de alinhamento."
        bbox_fr = draw.textbbox((0, 0), txt_rodape, font=fonte_rodape)
        tw_fr = bbox_fr[2] - bbox_fr[0]
        draw.text(((W_a4_px - tw_fr) // 2, H_a4_px - mm_para_px(3.0, dpi)), txt_rodape, fill=(110, 110, 110), font=fonte_rodape)

    return img_a4


# ==============================================================================
# RENDERIZADOR PDF: VETORIAL EM ESCALA 1:1 EXATA (REPORTLAB)
# ==============================================================================
def gerar_pdf_reportlab(todas_tiras, geom, caminho_pdf):
    """
    Gera o PDF vetorial em escala 1:1 rigorosa (A4 Retrato: 210 x 297 mm) usando ReportLab.
    """
    if not REPORTLAB_DISPONIVEL:
        print("[AVISO] ReportLab não disponível. O PDF vetorial não pôde ser gerado.")
        return False

    c = pdf_canvas.Canvas(caminho_pdf, pagesize=A4)
    largura_a4_pt, altura_a4_pt = A4  # Em pontos tipográficos (1 mm = rl_mm pt)

    T_mm = geom["tamanho_tag_mm"]
    W_tira_mm = geom["largura_tira_mm"]
    H_tira_mm = geom["altura_tira_mm"]
    H_aba_mm = geom["h_aba_cola_mm"]
    G_head_mm = geom["g_head_mm"]
    tiras_por_folha = geom["tiras_por_folha"]

    # Converte mm para pontos do ReportLab
    def to_pt(mm):
        return mm * rl_mm

    # Agrupa tiras por página
    paginas = []
    for i in range(0, len(todas_tiras), tiras_por_folha):
        paginas.append(todas_tiras[i:i + tiras_por_folha])

    total_paginas = len(paginas)

    # Pasta temporária para imagens de tags temporárias em alta definição
    pasta_tmp = os.path.join(os.path.dirname(caminho_pdf), "_tmp_tags_pdf")
    os.makedirs(pasta_tmp, exist_ok=True)

    for num_pag, tiras_da_pagina in enumerate(paginas, 1):
        # 1. Cabeçalho da página
        if num_pag == 1:
            # Cabeçalho completo com especificações APENAS na Página 1
            c.setFont("Helvetica-Bold", 8.0)
            c.setFillColor(colors.black)
            txt_titulo = f"FOLHA DE APRILTAGS 36h10 PARA CÚPULA — PÁGINA 1/{total_paginas} (ESCALA 1:1 REAL)"
            y_titulo_pt = altura_a4_pt - to_pt(3.2)
            c.drawString(to_pt(geom["margem_pagina_x"]), y_titulo_pt, txt_titulo)
            
            c.setFont("Helvetica", 6.0)
            c.setFillColor(colors.Color(0.3, 0.3, 0.3))
            txt_perm = (f"Permutação: ATIVA (k={K_PERMUTACAO}, N={TOTAL_TAGS_CUPULA}, passo={PASSO_GRAU_CUPULA:.2f}°)"
                        if geom.get("usar_permutacao") else "Permutação: DESATIVADA")
            txt_desc = (f"Tag: {T_mm:.0f}x{T_mm:.0f} mm | Espaçamento: {geom['distancia_entre_tags_mm']:.0f} mm | "
                        f"Espaço tag-borda: {ESPACO_TAG_BORDA_MM:.1f} mm | {txt_perm}")
            y_desc_pt = y_titulo_pt - to_pt(2.5)
            c.drawString(to_pt(geom["margem_pagina_x"]), y_desc_pt, txt_desc)
        else:
            # Nas páginas seguintes (2 a N): APENAS o número da página no topo
            c.setFont("Helvetica-Bold", 8.0)
            c.setFillColor(colors.Color(0.35, 0.35, 0.35))
            y_pag_pt = altura_a4_pt - to_pt(3.5)
            c.drawRightString(largura_a4_pt - to_pt(geom["margem_pagina_x"]), y_pag_pt, f"PÁGINA {num_pag}/{total_paginas}")

        # 2. Renderiza cada tira vertical como coluna
        for col_idx, (tira_idx, tags_da_tira) in enumerate(tiras_da_pagina):
            x_col_mm = geom["margem_pagina_x"] + col_idx * W_tira_mm
            # Coordenadas vetoriais exatas no ReportLab
            x_col_pt = to_pt(x_col_mm)
            w_tira_pt = to_pt(W_tira_mm)
            h_tira_pt = to_pt(H_tira_mm)
            
            y_topo_pt = altura_a4_pt - to_pt(geom["margem_topo_mm"])
            y_base_pt = y_topo_pt - h_tira_pt

            # Contorno externo PONTILHADO de corte da tira (para economizar tinta)
            c.saveState()
            c.setDash([2, 3])  # Pontilhado fino: 2pt traço, 3pt espaço
            c.setStrokeColor(colors.black)
            c.setLineWidth(0.6)
            c.rect(x_col_pt, y_base_pt, w_tira_pt, h_tira_pt)
            c.restoreState()

            # Rótulo acima da tira (centralizado e dimensionado para não sobrepor colunas vizinhas)
            c.setFont("Helvetica-Bold", 6.5)
            c.setFillColor(colors.Color(0.4, 0.4, 0.4))
            texto_label = f"TIRA {tira_idx + 1:02d}"
            texto_completo = f"TIRA {tira_idx + 1:02d} ({tags_da_tira[0]['grau']:.1f}° - {tags_da_tira[-1]['grau']:.1f}°)"
            
            if c.stringWidth(texto_completo, "Helvetica-Bold", 6.5) <= w_tira_pt - to_pt(4.0):
                texto_final = texto_completo
            else:
                texto_compacto = f"TIRA {tira_idx + 1:02d} ({tags_da_tira[0]['grau']:.0f}°-{tags_da_tira[-1]['grau']:.0f}°)"
                if c.stringWidth(texto_compacto, "Helvetica-Bold", 6.5) <= w_tira_pt - to_pt(4.0):
                    texto_final = texto_compacto
                else:
                    texto_final = texto_label
            
            y_lbl_pt = y_topo_pt + to_pt(1.2)
            c.drawCentredString(x_col_pt + w_tira_pt / 2.0, y_lbl_pt, texto_final)

            # ------------------------------------------------------------------
            # ABA DE COLA HACHURADA NO TOPO (Cobrir toda a largura da coluna)
            # ------------------------------------------------------------------
            h_aba_pt = to_pt(H_aba_mm)
            y_aba_base_pt = y_topo_pt - h_aba_pt
            
            # Hachura diagonal a 45 graus
            c.saveState()
            c.setStrokeColor(colors.Color(0.5, 0.5, 0.5))
            c.setLineWidth(0.5)
            # Clip na área da aba de cola
            path = c.beginPath()
            path.rect(x_col_pt, y_aba_base_pt, w_tira_pt, h_aba_pt)
            c.clipPath(path, stroke=0)
            
            passo_pt = to_pt(2.5)
            diag_total = w_tira_pt + h_aba_pt
            curr_pt = 0.0
            while curr_pt < diag_total + passo_pt:
                c.line(x_col_pt + curr_pt, y_aba_base_pt, x_col_pt, y_aba_base_pt + curr_pt)
                curr_pt += passo_pt
            c.restoreState()

            # Linha de alinhamento interna em preto sólido (para precisão ao sobrepor)
            c.setStrokeColor(colors.black)
            c.setLineWidth(1.0)
            c.line(x_col_pt, y_aba_base_pt, x_col_pt + w_tira_pt, y_aba_base_pt)

            # ------------------------------------------------------------------
            # TAGS E TEXTOS AO LONGO DA COLUNA VERTICAL
            # ------------------------------------------------------------------
            # Cursor Y descendo a partir do topo
            y_cursor_topo_mm = H_aba_mm + G_head_mm

            for tag in tags_da_tira:
                tag_id = tag["id"]
                grau = tag["grau"]
                grau_str = f"{int(grau)}°" if abs(grau - int(grau)) < 1e-4 else f"{grau:.1f}°"
                texto_id = f'id = "{tag_id}"'

                # Posição Y da tag no sistema ReportLab
                y_tag_topo_pt = y_topo_pt - to_pt(y_cursor_topo_mm)
                y_tag_base_pt = y_tag_topo_pt - to_pt(T_mm)
                x_tag_pt = x_col_pt + to_pt(ESPACO_TAG_BORDA_MM)
                t_pt = to_pt(T_mm)

                # Gera arquivo de imagem temporário da tag rotacionada 270°
                caminho_tag_tmp = os.path.join(pasta_tmp, f"tag_{tag_id}.png")
                tag_pil = gerar_matriz_apriltag(tag_id, resolucao_px=600)
                tag_pil_rot = tag_pil.rotate(270, expand=False)
                tag_pil_rot.save(caminho_tag_tmp)

                # Desenha imagem da AprilTag no PDF
                c.drawImage(caminho_tag_tmp, x_tag_pt, y_tag_base_pt, width=t_pt, height=t_pt)
                
                # Borda sutil
                c.setStrokeColor(colors.Color(0.8, 0.8, 0.8))
                c.setLineWidth(0.3)
                c.rect(x_tag_pt, y_tag_base_pt, t_pt, t_pt)

                # Textos nas margens laterais rotacionados 270° para uso horizontal:
                # Lado direito: id = "x"
                # Lado esquerdo: grau
                c.saveState()
                c.setFont("Helvetica-Bold", 8)
                c.setFillColor(colors.black)
                
                # id = "x" na margem direita
                x_id_center = x_tag_pt + t_pt + to_pt(ESPACO_TAG_BORDA_MM / 2.0)
                y_id_center = y_tag_base_pt + t_pt / 2.0
                c.translate(x_id_center, y_id_center)
                c.rotate(270)
                c.drawCentredString(0, -to_pt(1.0), texto_id)
                c.restoreState()

                # grau na margem esquerda
                c.saveState()
                c.setFont("Helvetica-Bold", 8)
                c.setFillColor(colors.black)
                x_g_center = x_col_pt + to_pt(ESPACO_TAG_BORDA_MM / 2.0)
                y_g_center = y_tag_base_pt + t_pt / 2.0
                c.translate(x_g_center, y_g_center)
                c.rotate(270)
                c.drawCentredString(0, -to_pt(1.0), grau_str)
                c.restoreState()

                # Avança cursor Y
                y_cursor_topo_mm += 2.0 * T_mm

            # Indicação da tira na parte de baixo (ex: 01, 02)
            c.setFont("Helvetica-Bold", 9)
            c.setFillColor(colors.black)
            c.drawCentredString(x_col_pt + w_tira_pt / 2.0, y_base_pt + to_pt(2.5),
                                f"{tira_idx + 1:02d}")

        # Rodapé da folha A4 (apenas na página 1)
        if num_pag == 1:
            c.setFont("Helvetica", 6.5)
            c.setFillColor(colors.Color(0.4, 0.4, 0.4))
            c.drawCentredString(largura_a4_pt / 2.0, to_pt(2.5),
                                "Instruções: Recorte as colunas nas linhas pontilhadas. Passe cola na área hachurada e sobreponha o corte da tira anterior na linha de alinhamento.")

        c.showPage()

    c.save()

    # Limpeza de arquivos temporários
    try:
        for f in os.listdir(pasta_tmp):
            os.remove(os.path.join(pasta_tmp, f))
        os.rmdir(pasta_tmp)
    except Exception:
        pass

    return True


# ==============================================================================
# FLUXO PRINCIPAL E INTERFACE CLI AUTOMATIZADA
# ==============================================================================
def executar_gerador():
    parser = argparse.ArgumentParser(
        description="Gera folhas A4 com tiras verticais de AprilTags 36h10 com área de cola hachurada calculada."
    )
    parser.add_argument("--tamanho", type=float, default=None, help="Tamanho da tag em mm (ex: 40 para 40x40 mm)")
    parser.add_argument("--qtd", type=int, default=None, help="Quantidade total de tags a gerar")
    parser.add_argument("--inicio", type=int, default=None, help="Primeiro ID (modo sem permutação) ou Slot inicial (modo com permutação)")
    parser.add_argument("--grau-inicial", type=float, default=None, help="Grau da primeira tag (padrão: 0.0°)")
    parser.add_argument("--passo-grau", type=float, default=None, help="Variação de graus por tag (usado no modo sem permutação)")
    parser.add_argument("--permutacao", dest="usar_permutacao", action="store_true", default=None, help="Ativa permutação matemática de IDs (k)")
    parser.add_argument("--sem-permutacao", dest="usar_permutacao", action="store_false", help="Desativa permutação (IDs sequenciais 0, 1, 2...)")
    parser.add_argument("--saida-dir", type=str, default=None, help="Diretório onde salvar os arquivos gerados")
    args = parser.parse_args()

    print("\n" + "=" * 76)
    print("  GERADOR DE FOLHAS A4 DE APRILTAGS 36h10 (CÚPULA) — VERSÃO 2.0 AUTOMÁTICA")
    print("=" * 76)

    # Determina se deve rodar no modo interativo ou automático direto
    modo_interativo = (len(sys.argv) == 1 and sys.stdin.isatty())

    # 1. Modo de Permutação: CLI > Prompt Interativo > Configuração do código
    if args.usar_permutacao is not None:
        usar_permutacao = args.usar_permutacao
    elif modo_interativo:
        padrao_p = "S" if USAR_PERMUTACAO else "N"
        try:
            resp_p = input(f"\n• Usar permutação matemática k={K_PERMUTACAO} (ID diferente do ângulo)? [S/n, padrão: {padrao_p}]: ").strip().upper()
            if resp_p == "S":
                usar_permutacao = True
            elif resp_p == "N":
                usar_permutacao = False
            else:
                usar_permutacao = USAR_PERMUTACAO
        except Exception:
            usar_permutacao = USAR_PERMUTACAO
    else:
        usar_permutacao = USAR_PERMUTACAO

    # 2. Coleta de parâmetros
    if args.tamanho is not None:
        tamanho_tag_mm = float(args.tamanho)
    elif modo_interativo:
        try:
            resp = input("• Digite o tamanho de cada tag em milímetros [padrão: 40]: ").strip()
            tamanho_tag_mm = float(resp) if resp else 40.0
        except Exception:
            tamanho_tag_mm = 40.0
    else:
        tamanho_tag_mm = 40.0

    if args.qtd is not None:
        qtd_tags = int(args.qtd)
    elif modo_interativo:
        try:
            resp = input("• Digite a quantidade total de tags [padrão: 9]: ").strip()
            qtd_tags = int(resp) if resp else 9
        except Exception:
            qtd_tags = 9
    else:
        qtd_tags = 9

    # Configuração de ângulo e IDs segundo o modo de permutação
    if usar_permutacao:
        passo_grau = PASSO_GRAU_CUPULA
        if args.grau_inicial is not None:
            grau_inicial = float(args.grau_inicial)
            slot_inicial = int(round((grau_inicial % 360.0) / passo_grau)) % TOTAL_TAGS_CUPULA
        elif args.inicio is not None:
            slot_inicial = int(args.inicio) % TOTAL_TAGS_CUPULA
            grau_inicial = (slot_inicial * passo_grau) % 360.0
        elif modo_interativo:
            try:
                resp_g = input(f"• Ângulo inicial da sequência em graus [padrão: 0.0°]: ").strip()
                grau_inicial = float(resp_g) if resp_g else 0.0
            except Exception:
                grau_inicial = 0.0
            slot_inicial = int(round((grau_inicial % 360.0) / passo_grau)) % TOTAL_TAGS_CUPULA
        else:
            slot_inicial = 0
            grau_inicial = 0.0
        primeiro_id = None
    else:
        if args.inicio is not None:
            primeiro_id = int(args.inicio)
        elif modo_interativo:
            try:
                resp = input("• Digite o primeiro ID da tag (ex: 0 ou 3) [padrão: 0]: ").strip()
                primeiro_id = int(resp) if resp else 0
            except Exception:
                primeiro_id = 0
        else:
            primeiro_id = 0

        passo_sugerido = round(360.0 / qtd_tags, 2)
        if args.passo_grau is not None:
            passo_grau = float(args.passo_grau)
        elif modo_interativo:
            try:
                resp = input(f"• Passo em graus por tag [Enter para automático = {passo_sugerido}°]: ").strip()
                passo_grau = float(resp) if resp else passo_sugerido
            except Exception:
                passo_grau = passo_sugerido
        else:
            passo_grau = passo_sugerido

        grau_inicial = float(args.grau_inicial) if args.grau_inicial is not None else 0.0
        slot_inicial = 0

    # Diretório de saída
    if args.saida_dir:
        diretorio_saida = os.path.abspath(args.saida_dir)
    else:
        diretorio_saida = os.path.join(os.path.dirname(os.path.abspath(__file__)), "tags_impressao_a4")
    os.makedirs(diretorio_saida, exist_ok=True)
    pasta_tiras = os.path.join(diretorio_saida, "tiras_individuais")
    os.makedirs(pasta_tiras, exist_ok=True)

    # 3. CÁLCULO DA GEOMETRIA
    geom = calcular_geometria_vertical(tamanho_tag_mm, qtd_tags, usar_permutacao=usar_permutacao)

    print("\n" + "-" * 76)
    print("  PARÂMETROS GEOMÉTRICOS E MATEMÁTICOS:")
    print("-" * 76)
    if usar_permutacao:
        print(f"  • Modo de Permutação: ATIVA (k = {K_PERMUTACAO}, N = {TOTAL_TAGS_CUPULA}, k_inv = {K_INV})")
        print(f"  • Passo angular da cúpula: {PASSO_GRAU_CUPULA:.2f}° por tag")
        print(f"  • Decodificação câmera: graus = ((id * {K_INV}) % {TOTAL_TAGS_CUPULA}) * {PASSO_GRAU_CUPULA:.2f}")
    else:
        print("  • Modo de Permutação: DESATIVADA (IDs sequenciais simples)")
        print(f"  • Passo angular: {passo_grau:.2f}° por tag")
    print(f"  • Tamanho de cada tag AprilTag: {geom['tamanho_tag_mm']:.1f} x {geom['tamanho_tag_mm']:.1f} mm")
    print(f"  • Espaçamento entre tags (gap 1:1): {geom['distancia_entre_tags_mm']:.1f} mm")
    print(f"  • Espaço tag-borda (fixo no código): {ESPACO_TAG_BORDA_MM:.1f} mm em cada lado")
    print(f"  • Largura de cada tira vertical: {geom['largura_tira_mm']:.1f} mm")
    print(f"  • Altura de cada tira vertical: {geom['altura_tira_mm']:.1f} mm")
    print(f"  • Aba de cola HACHURADA: {geom['h_aba_cola_mm']:.1f} mm de altura (largura total da tira)")
    print(f"  • Capacidade máxima calculada: {geom['tags_por_tira']} tags por tira (sem corte indesejado)")
    print(f"  • Disposição na folha A4 (Retrato): {geom['tiras_por_folha']} tiras verticais lado a lado")
    print(f"  • Total de tiras necessárias: {geom['total_tiras']} tiras")
    print(f"  • Total de folhas A4 necessárias: {geom['total_folhas']} folha(s)")
    print(f"  • Emenda de colagem: Distância rigorosamente garantida = {geom['distancia_entre_tags_mm']:.1f} mm")
    print("-" * 76)

    # 4. CONSTRÓI A LISTA DE TAGS E DISTRIBUIÇÃO EM TIRAS
    todas_tags = []
    if usar_permutacao:
        for i in range(qtd_tags):
            slot_idx = (slot_inicial + i) % TOTAL_TAGS_CUPULA
            grau = (slot_idx * passo_grau) % 360.0
            tag_id = (slot_idx * K_PERMUTACAO) % TOTAL_TAGS_CUPULA
            todas_tags.append({"id": tag_id, "grau": grau, "slot": slot_idx})
    else:
        for i in range(qtd_tags):
            tag_id = primeiro_id + i
            grau = (grau_inicial + i * passo_grau) % 360.0
            todas_tags.append({"id": tag_id, "grau": grau, "slot": i})

    todas_tiras = []
    idx_tag = 0
    for tira_idx in range(geom["total_tiras"]):
        tags_nesta_tira = todas_tags[idx_tag:idx_tag + geom["tags_por_tira"]]
        todas_tiras.append((tira_idx, tags_nesta_tira))
        idx_tag += len(tags_nesta_tira)

    # 5. GERAÇÃO DO PDF VETORIAL (ESCALA 1:1)
    caminho_pdf = os.path.join(diretorio_saida, "folhas_apriltags_a4_escala_real.pdf")
    print("\n[1/3] Gerando PDF vetorial em escala 1:1...")
    sucesso_pdf = gerar_pdf_reportlab(todas_tiras, geom, caminho_pdf)
    if sucesso_pdf:
        print(f"  [OK] PDF gerado com sucesso: {caminho_pdf}")
    else:
        print("  [FALHA] Falha ao gerar PDF.")

    # 6. GERAÇÃO DAS IMAGENS PNG DAS FOLHAS A4 (300 DPI)
    print("\n[2/3] Gerando imagens PNG das folhas A4 em 300 DPI...")
    tiras_por_folha = geom["tiras_por_folha"]
    total_folhas = geom["total_folhas"]
    for folha_idx in range(total_folhas):
        inicio_tiras = folha_idx * tiras_por_folha
        tiras_da_folha = todas_tiras[inicio_tiras:inicio_tiras + tiras_por_folha]
        num_pag = folha_idx + 1
        img_a4 = renderizar_folha_a4_pil(tiras_da_folha, geom, num_pag, total_folhas, dpi=DPI_PADRAO)
        caminho_png_a4 = os.path.join(diretorio_saida, f"folha_a4_pagina_{num_pag:02d}_300dpi.png")
        img_a4.save(caminho_png_a4, "PNG")
        print(f"  [OK] Folha {num_pag:02d}/{total_folhas:02d} PNG salva: {caminho_png_a4}")

    # 7. GERAÇÃO DAS TIRAS INDIVIDUAIS (VERTICAL E HORIZONTAL)
    print("\n[3/3] Gerando tiras individuais (vertical e horizontal)...")
    for tira_idx, tags_da_tira in todas_tiras:
        img_tira_vert = renderizar_tira_vertical_pil(tags_da_tira, geom, tira_idx, dpi=DPI_PADRAO)
        
        # Salva vertical (como impressa na folha)
        caminho_tira_v = os.path.join(pasta_tiras, f"tira_{tira_idx + 1:02d}_vertical.png")
        img_tira_vert.save(caminho_tira_v, "PNG")

        # Salva horizontal (como será montada ao redor da cúpula: girada 90° anti-horário)
        img_tira_horiz = img_tira_vert.rotate(90, expand=True)
        caminho_tira_h = os.path.join(pasta_tiras, f"tira_{tira_idx + 1:02d}_horizontal.png")
        img_tira_horiz.save(caminho_tira_h, "PNG")
        
        ids_str = ", ".join(f"ID {t['id']} ({t['grau']:.1f}°)" for t in tags_da_tira)
        print(f"  [OK] Tira {tira_idx + 1:02d} gerada: {ids_str}")

    print("\n" + "=" * 76)
    print("  PROCESSO CONCLUÍDO COM SUCESSO!")
    print(f"  Arquivos disponíveis em: {diretorio_saida}")
    print("=" * 76 + "\n")


if __name__ == "__main__":
    executar_gerador()
