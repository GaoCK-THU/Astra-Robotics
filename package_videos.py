"""Add chapter markers to the three renders without re-encoding any media."""
from pathlib import Path
import argparse, os, subprocess, tempfile, json
ROOT = Path(__file__).resolve().parent
CASES = [
 ('01-Manipulation.mp4','Deformable object manipulation',30,2806,
  '01_manipulation/build/01_manipulation.mp4',
  [(0,'Travel bag'),(523,'Bottle opening and pouring'),(1400,'Gantry service loop'),
   (1616,'Cable routing'),(1862,'Carbon-fiber cloth'),(2069,'O-ring installation'),
   (2226,'Coolant hose'),(2373,'Flat cable insertion'),(2528,'Zip-seal bag')]),
 ('02-Percussion.mp4','Dual-arm percussion',60,1680,'02_percussion/02.mp4',
  [(0,'Contact excitation'),(240,'Two-way coupling'),(480,'Structural modes'),
   (690,'Vibration response'),(960,'Acoustic radiation'),(1165,'Hi-hat sequence'),(1440,'Resonance decay')]),
 ('03-Cable-Calibration.mp4','Cable motion calibration',25,1650,'03_cable/03.mp4',
  [(f,f'Trial {i}') for i,f in enumerate([0,304,556,754,1037,1281,1449],1)])]

def pack(i,src,dest):
    name,title,fps,n,_,chapters=CASES[i-1]
    assert src.is_file(), src
    dest.mkdir(exist_ok=True,parents=True)
    output=dest/name
    if output.exists():
        raise FileExistsError(output)
    text=';FFMETADATA1\ntitle='+title+'\n'
    for (a,caption), (b,_) in zip(chapters,chapters[1:]+[(n,'')]):
        text+=f'[CHAPTER]\nTIMEBASE=1/{fps}\nSTART={a}\nEND={b}\ntitle={caption}\n'
    with tempfile.TemporaryDirectory(dir=dest) as d:
        temp=Path(d)/name
        meta=Path(d)/'chapters.txt'
        meta.write_text(text,encoding='utf-8')
        cmd=[os.getenv('FFMPEG','ffmpeg'),'-nostdin','-v','error','-xerror','-i',str(src),
             '-f','ffmetadata','-i',str(meta),'-map','0:v:0']
        if i==2:cmd+=['-map','0:a:0','-metadata:s:a:0','handler_name=Simulated percussion']
        cmd+=['-map_metadata','1','-map_chapters','1','-c','copy','-video_track_timescale','60000',
              '-movflags','+faststart',str(temp)]
        subprocess.run(cmd,check=True)
        temp.replace(output)
    return output

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('destination',type=Path)
    p.add_argument('--case',type=int,choices=range(1,4))
    p.add_argument('--input',type=Path)
    args=p.parse_args()
    if args.input and not args.case:p.error('--input requires --case')
    for i in ([args.case] if args.case else [1,2,3]):
        fp=args.input or ROOT/'cases'/CASES[i-1][4]
        print(pack(i,fp,args.destination))
