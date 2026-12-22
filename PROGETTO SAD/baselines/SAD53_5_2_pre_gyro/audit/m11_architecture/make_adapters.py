"""Generate diagnostics from the hash-pinned M11.6/M11.8 drivers."""
import argparse
import hashlib
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('app', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    audit = args.app / 'audit'
    manifests = (audit/'m11/SAD53_M11_sources.sha256',
                 audit/'m11_integration/SAD53_M11_Integration_sources.sha256')
    hashes = {}
    for manifest in manifests:
        for line in manifest.read_text().splitlines():
            digest, path = line.split('  ', 1)
            hashes[path] = digest

    def source(path):
        data = (args.app / path).read_bytes()
        assert hashlib.sha256(data).hexdigest() == hashes[path], path
        return data.decode()

    for name in ('Acquire', 'Replay'):
        old = f'SAD53_M11_Global{name}'
        new = f'SAD53_M11_Arch{name}'
        data = source(f'audit/m11_integration/{old}.m')
        data = data.replace(old, new).replace('SAD53_M11_GlobalSolar', 'SAD53_M11_ArchSolar')
        (args.output/f'{new}.m').write_text(data)

    original = 'SAD53_M11_Fixture'
    new = 'SAD53_M11_ArchFixture'
    data = source(f'audit/m11/{original}.m').replace(original, new)
    assert data.count('names = strings(5,6);') == 1
    data = data.replace('names = strings(5,6);','names = strings(5,11);')
    before = "    names(i,6) = tap(optical,ph.Outport,sprintf('M11_D%d',i),'dt_test');"
    after = before + """
    ph = get_param([optical '/Product1'],'PortHandles');
    names(i,7) = tap(optical,ph.Outport,sprintf('H_nom_%d',i),'dt_test');
    mis = getSimulinkBlockHandle([optical '/Misalignment']);
    if mis~=-1
        ph = get_param(mis,'PortHandles');
    end
    names(i,8) = tap(optical,ph.Outport,sprintf('H_real_%d',i),'dt_test');
    ph = get_param(optical,'PortHandles');
    for j=1:3
        names(i,j+8) = tap(model,ph.Outport(j),sprintf('H_opt_%d_%d',i,j),'dt_test');
    end"""
    assert data.count(before) == 1
    data = data.replace(before,after).replace('    for j = 1:6\n','    for j = 1:11\n')
    data = data.replace("save(fullfile(runtime,'lastFixture.mat'),'result','sun','body','light','stopTime','-v7');",
                        "assert(isfolder(runtime));")
    (args.output/f'{new}.m').write_text(data)


if __name__ == '__main__':
    main()
