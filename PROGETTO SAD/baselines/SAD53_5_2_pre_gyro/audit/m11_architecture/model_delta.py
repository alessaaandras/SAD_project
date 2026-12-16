"""Build or verify the reversible geometric delta against the frozen M11.8 models."""
import argparse
from copy import copy
from pathlib import Path
import re
from xml.etree import ElementTree as ET
import zipfile


MODELS = {
    'SUN_SENSORS/SAD53_SunSensor_Testbench.slx': (31, 117, 137, 157, 177),
    'ProjectSimulink_V1.slx': (983, 1036, 1089, 1142, 1195),
}
ROOT = 'simulink/systems/system_root.xml'


def update_branch(data, sensor, matrix_sid, product_sid):
    source = data.decode()
    tree = ET.fromstring(source)
    blocks = {b.attrib['Name']: b for b in tree.findall('Block')}
    mount = blocks[f'A_S{sensor}B']
    nominal = blocks['Product1']
    demux = blocks['Demux']
    assert mount.attrib['BlockType'] == 'Constant'
    assert nominal.attrib['BlockType'] == 'Product'
    assert nominal.findtext("P[@Name='Multiplication']") == 'Matrix(*)'
    assert demux.attrib['BlockType'] == 'Demux'
    n, d = (item.attrib['SID'] for item in (nominal, demux))
    old = f'<P Name="Value">Sensors.Sun.A_SB_real(:,:,{sensor})</P>'
    assert source.count(old) == 1
    source = source.replace(old, old.replace('A_SB_real', 'A_SB'))
    signal_name = nominal.findtext("PortProperties/Port/P[@Name='Name']")
    start = source.index(f'SID="{n}">')
    finish = source.index('</Block>', start)
    old_label = f'<P Name="Name">{signal_name}</P>'
    assert source[start:finish].count(old_label) == 1
    source = source[:start] + source[start:finish].replace(old_label, '<P Name="Name">s_S_nom</P>').replace(
        '[200, 312, 230, 343]', '[145, 312, 209, 343]') + source[finish:]
    pattern = r'^  <Line>\n.*?^  </Line>\n'
    body = blocks['s_B'].attrib['SID']
    inputs = [link for link in re.finditer(pattern, source, re.S | re.M)
              if f'<P Name="Src">{body}#out:1</P>' in link[0]]
    assert len(inputs) == 1 and f'{n}#in:2' in inputs[0][0]
    old_points = '<P Name="Points">[0, 33; 120, 0; 0, 32]</P>'
    assert old_points in inputs[0][0]
    replacement = inputs[0][0].replace(old_points, old_points.replace('120', '55'))
    source = source[:inputs[0].start()] + replacement + source[inputs[0].end():]
    annotations = [ann for ann in re.finditer(r'^  <Annotation .*?^  </Annotation>\n', source, re.S | re.M)
                   if 's_S1 vettore solare rispetto agli assi del sensore' in ann[0]]
    assert len(annotations) == 1
    obsolete = annotations[0]
    label = obsolete[0].replace('s_S1 vettore solare rispetto agli assi del sensore',
                                'Montaggio nominale e rotazione di errore')
    label = label.replace('[258, 291, 349, 324]', '[145, 365, 320, 392]')
    source = source[:obsolete.start()] + label + source[obsolete.end():]

    links = [candidate for candidate in re.finditer(pattern, source, re.S | re.M)
             if f'<P Name="Src">{n}#out:1</P>' in candidate[0]]
    assert len(links) == 1 and f'<P Name="Dst">{d}#in:1</P>' in links[0][0]
    assert '<Branch>' not in links[0][0]
    patch = links[0][0].replace(f'<P Name="Name">{signal_name}</P>', '<P Name="Name">s_S_real</P>')
    patch = patch.replace(f'{n}#out:1', f'{product_sid}#out:1')
    orders = [int(x) for x in re.findall(r'<P Name="ZOrder">(\d+)</P>', source)]
    z = max(orders) + 1
    links_added = f'''  <Line>
    <P Name="Name">s_S_nom</P>
    <P Name="ZOrder">{z + 2}</P>
    <P Name="Labels">[1, 0]</P>
    <P Name="Src">{n}#out:1</P>
    <P Name="Points">[23, 0; 0, 7]</P>
    <P Name="Dst">{product_sid}#in:2</P>
  </Line>
  <Line>
    <P Name="ZOrder">{z + 3}</P>
    <P Name="Src">{matrix_sid}#out:1</P>
    <P Name="Points">[10, 0; 0, 35]</P>
    <P Name="Dst">{product_sid}#in:1</P>
  </Line>
'''
    source = source[:links[0].start()] + patch + links_added + source[links[0].end():]
    blocks_added = f'''  <Block BlockType="Constant" Name="A_mis" SID="{matrix_sid}">
    <P Name="Position">[170, 270, 214, 300]</P>
    <P Name="ZOrder">{z}</P>
    <P Name="HideAutomaticName">off</P>
    <P Name="Value">Sensors.Sun.A_mis(:,:,{sensor})</P>
  </Block>
  <Block BlockType="Product" Name="Misalignment" SID="{product_sid}">
    <PortCounts in="2" out="1"/>
    <P Name="Position">[260, 312, 316, 343]</P>
    <P Name="ZOrder">{z + 1}</P>
    <P Name="Inputs">**</P>
    <P Name="Multiplication">Matrix(*)</P>
    <P Name="HideAutomaticName">off</P>
    <PortProperties>
      <Port Type="out" Index="1">
        <P Name="Name">s_S_real</P>
      </Port>
    </PortProperties>
  </Block>
'''
    position = source.index('  <Line>')
    return (source[:position] + blocks_added + source[position:]).encode()


def delta(original, systems):
    root = original.read(ROOT)
    match = re.search(rb'<P Name="SIDHighWatermark">(\d+)</P>', root)
    high = int(match[1])
    changes = {ROOT: root[:match.start(1)] + str(high + 10).encode() + root[match.end(1):]}
    for i, sid in enumerate(systems, start=1):
        name = f'simulink/systems/system_{sid}.xml'
        changes[name] = update_branch(original.read(name), i, high + 2*i - 1, high + 2*i)
    return changes


def check_graph(archive, systems):
    signatures = []
    for i, sid in enumerate(systems, 1):
        system = ET.fromstring(archive.read(f'simulink/systems/system_{sid}.xml'))
        blocks = {b.attrib['Name']: b for b in system.findall('Block')}
        names = [f'A_S{i}B', 'Product1', 'A_mis', 'Misalignment', 'Demux', 's_B']
        n, p, a, m, d, b = [blocks[name].attrib['SID'] for name in names]
        assert blocks[f'A_S{i}B'].findtext("P[@Name='Value']") == f'Sensors.Sun.A_SB(:,:,{i})'
        assert blocks['A_mis'].findtext("P[@Name='Value']") == f'Sensors.Sun.A_mis(:,:,{i})'
        assert blocks['Misalignment'].findtext("P[@Name='Multiplication']") == 'Matrix(*)'
        actual = {(line.findtext("P[@Name='Src']"), line.findtext("P[@Name='Dst']"))
                  for line in system.findall('Line')}
        expected = {(n+'#out:1', p+'#in:1'), (b+'#out:1', p+'#in:2'),
                    (a+'#out:1', m+'#in:1'), (p+'#out:1', m+'#in:2'),
                    (m+'#out:1', d+'#in:1')}
        assert expected <= actual
        signatures.append([block.attrib['BlockType'] for block in (blocks[k] for k in names)])
    return signatures


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('app', type=Path)
    parser.add_argument('before', type=Path, help='Frozen application root')
    parser.add_argument('--build', action='store_true')
    args = parser.parse_args()
    signatures = []
    for name, systems in MODELS.items():
        original, candidate = args.before / name, args.app / name
        with zipfile.ZipFile(original) as src:
            changes = delta(src, systems)
            if args.build and candidate.read_bytes() == original.read_bytes():
                temp = candidate.with_suffix('.m11tmp')
                with zipfile.ZipFile(temp, 'x') as out:
                    out.comment = src.comment
                    for entry in src.infolist():
                        out.writestr(copy(entry), changes.get(entry.filename, src.read(entry.filename)))
                temp.chmod(candidate.stat().st_mode)
                temp.replace(candidate)
            with zipfile.ZipFile(candidate) as out:
                assert src.namelist() == out.namelist()
                assert src.comment == out.comment
                for member in src.namelist():
                    expected = changes.get(member, src.read(member))
                    assert out.read(member) == expected, member
                signatures.append(check_graph(out, systems))
            print(f'{name}: 5 rami geometrici, 10 blocchi standard, SIDHighWatermark +10; altri membri identici.')
    assert signatures[0] == signatures[1]
    print('H01 statico: struttura B→S nominale→S reale equivalente sui cinque rami di banco e globale.')


if __name__ == '__main__':
    main()
