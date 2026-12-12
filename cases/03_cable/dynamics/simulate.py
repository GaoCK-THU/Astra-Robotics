"""Reproduce all seven takes. This entry point sees no targets of any kind.
The solver's ASCII output is concatenated byte for byte without resampling."""
import hashlib,json,subprocess,sys
from pathlib import Path
import numpy as np
from controls import HERE,get_input,command,settings,write

def freeze(source,output,step_override=0):
    data=json.loads(Path(source).read_text())
    params=np.asarray(data['params'] if 'params' in data else data['best'][2])
    if params.ndim==1:params=np.tile(params,(7,1))
    names=[v[0]for v in settings()]
    assert (names[:len(data['names'])]==data['names'])
    values=[dict(zip(names,np.pad(row,(0,len(names)-len(row)))))for row in params]
    Path(output).write_text(json.dumps(dict(substeps=step_override or data['steps'],takes=values),indent=2)+'\n')

def launch(params='parameters.json',outname='raw.txt',gravity=9.81):
    data=json.loads(Path(params).read_text())
    lengths,boundary=get_input()
    edges=[*np.flatnonzero(boundary[:,0]),len(boundary)]
    assert len(edges)==len(data['takes'])+1
    directory=HERE/'runs'
    directory.mkdir(exist_ok=True)
    records=[]
    result=[]
    for i,(a,b)in enumerate(zip(edges,edges[1:])):
        p=np.array([data['takes'][i][row[0]]for row in settings()])
        r,u,args=command(lengths,boundary[a:b],p,data['substeps'])
        args[5]=str(gravity)
        inputs=directory/f'drive_{i+1}.txt'
        outputs=directory/f'raw_{i+1}.txt'
        write(inputs,r,u)
        subprocess.run([str(HERE/'cable'),str(inputs),str(outputs),*args],check=True)
        payload=outputs.read_bytes()
        assert len(payload.splitlines())==b-a
        records.append(dict(take=i+1,frames=int(b-a),args=args,
          input_sha256=hashlib.sha256(inputs.read_bytes()).hexdigest(),raw_sha256=hashlib.sha256(payload).hexdigest()))
        result.append(payload)
    Path(outname).write_bytes(b''.join(result))
    if outname=='raw.txt':
        Path('runs.json').write_text(json.dumps(records,indent=2)+'\n')

if __name__=='__main__':
    if len(sys.argv)==1:
        launch()
    else:
        name=sys.argv[2]; param=name+'.json'
        freeze(sys.argv[1],param,int(sys.argv[3])if len(sys.argv)>3 else 0)
        launch(param,name+'.txt',float(sys.argv[4])if len(sys.argv)>4 else 9.81)
