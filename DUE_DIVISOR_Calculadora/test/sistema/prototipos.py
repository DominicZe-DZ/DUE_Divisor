#!/usr/bin/env python3
# Genera los prototipos de las funciones del sketch (lo que hace el IDE de Arduino
# antes de compilar), para poder compilar el .ino tal cual en el PC.
import re, sys
src = open(sys.argv[1], encoding='utf-8').read()
protos = []
for m in re.finditer(r'^(?!static\b)([A-Za-z_][\w \*]*?[\w\*])\s+(\**\w+)\s*\(([^()]*)\)\s*\{', src, re.M):
    tipo, nombre, args = m.group(1), m.group(2), ' '.join(m.group(3).split())
    if nombre in ('if', 'while', 'for', 'switch') or tipo.strip() in ('else', 'return'):
        continue
    protos.append(f'{tipo} {nombre}({args});')
print('// Generado por prototipos.py: no editar')
print('\n'.join(protos))
