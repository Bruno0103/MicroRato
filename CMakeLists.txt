# ==============================================================================
# CMakeLists.txt raiz do firmware MicroRato (X TUR - UFU 2026)
# Alvo: ESP32-WROVER-E 16MB (Waveshare ESP32-DEV-KIT-XX) sobre ESP-IDF v6.1.0
# ==============================================================================

# Requisito mínimo de CMake exigido pelo sistema de build do ESP-IDF v6.1.0.
cmake_minimum_required(VERSION 3.22)

# Por padrão, o ESP-IDF descobre automaticamente todos os componentes presentes
# no diretório "components/" na raiz do projeto, além de "main/".
# Mantemos explícito o registro de EXTRA_COMPONENT_DIRS caso novos diretórios
# externos sejam adicionados futuramente sem alterar a convenção padrão IDF.
# (Como "components" já faz parte da busca padrão, não é necessário duplicá-lo.)

# Importa o framework CMake oficial do ESP-IDF a partir da variável IDF_PATH.
# Deve preceder obrigatoriamente a declaração project(MicroRato).
include($ENV{IDF_PATH}/tools/cmake/project.cmake)

# Define o nome do projeto e dispara o pipeline de configuração/build do IDF.
project(MicroRato)
