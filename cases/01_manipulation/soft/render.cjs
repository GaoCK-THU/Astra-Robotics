const fs=require('node:fs'),os=require('node:os'),path=require('node:path'),{pathToFileURL}=require('node:url'),{execFileSync}=require('node:child_process'),{chromium}=require('playwright')
const dir=__dirname,root=path.resolve(dir,'../../..'),output=path.resolve(process.env.OUT_DIR||dir)
const fontdir=process.env.DV_FONTS||'/usr/share/fonts/truetype/dejavu'
const picks=[0,20,41,69,83,111,146,162,189,215,237,265,280,305,320,359,410,455,505,540,605,655,705,760,807,900,935,975,1078,1112,1222,1385,1460,2392,2480,2550,2611,2658,2683,2772]
const load=(file,fmt)=>'data:'+fmt+';base64,'+fs.readFileSync(file).toString('base64')
;(async()=>{
 fs.mkdirSync(output,{recursive:true})
 const tmp=fs.mkdtempSync(path.join(os.tmpdir(),'studio-'));let b
 try{
  execFileSync(process.env.ESBUILD||'esbuild',[path.join(dir,'scene.js'),'--bundle','--alias:three='+path.join(root,'vendor/three.module.min.js'),'--outfile='+path.join(tmp,'s.js')])
  fs.writeFileSync(path.join(tmp,'p.html'),'<meta charset=utf-8><script src=s.js></script>')
  b=await chromium.launch({executablePath:process.env.CHROME||(process.platform==='darwin'?'/Applications/Google Chrome.app/Contents/MacOS/Google Chrome':undefined),headless:true,args:['--enable-gpu','--ignore-gpu-blocklist',...(process.env.ANGLE||process.platform==='darwin'?['--use-angle='+(process.env.ANGLE||'metal')]:[]),'--disable-renderer-backgrounding','--disable-background-timer-throttling']})
  const page=await b.newPage()
  page.on('pageerror',e=>console.log(e));page.on('console',m=>{if(m.type()==='error')console.log(m.text().slice(0,250))})
  await page.goto(pathToFileURL(path.join(tmp,'p.html')).href)
  for(const [key,name] of [['stream','liquid.bin'],['drops','drops.bin']]){
    const buf=fs.readFileSync(path.join(process.env.LIQUID_DIR||dir,name)), step=3*1024*1024
    for(let i=0;i<buf.length;i+=step){
      await page.evaluate(([k,chunk])=>{(window.mediaParts??={})[k]=(window.mediaParts[k]||'')+atob(chunk)},[key,buf.subarray(i,i+step).toString('base64')])
    }
  }
  await page.evaluate(a=>window.init(a),{Body:load(path.join(fontdir,'DejaVuSans.ttf'),'font/ttf'),Bold:load(path.join(fontdir,'DejaVuSans-Bold.ttf'),'font/ttf')})
  const args=process.argv.slice(2)
  if(args[0]==='film'){
   for (const [start,end,name]of (args[1]==='gantry'?[[1380,1616,'gantry']]:args[1]==='close'?[[931,1086,'close']]:[[0,1616,'early'],[2373,2806,'late']])){
    if(args[1]&&args[1]!==name)continue
    await page.evaluate(()=>startCapture())
    const raw=path.join(tmp,name+'.h264')
    for(let i=start;i<end;i+=30){
     let j=Math.min(end,i+30)
     const [n,data]=await page.evaluate(([a,b])=>capture(a,b),[i,j])
     if(n!==j-i)throw Error('frames '+n)
     fs.appendFileSync(raw,Buffer.from(data,'base64'));if((i-start)%300===0)console.log(i)
    }
    execFileSync(process.env.FFMPEG||'ffmpeg',['-y','-v','error','-r','30','-f','h264','-i',raw,'-c:v','copy','-movflags','faststart',path.join(output,name+'.mp4')])
   }
  }else{
   for(let f of (args.length?args.map(Number):picks)){
    const q=await page.evaluate(f=>{drawFrame(f);return film.toDataURL('image/jpeg',.96).split(',')[1]},f)
    fs.writeFileSync(path.join(output,'v'+f+'.jpg'),Buffer.from(q,'base64'))
   }
  }
 }finally{
  if(b)await b.close()
  for(let f of fs.readdirSync(tmp))fs.unlinkSync(path.join(tmp,f))
  fs.rmdirSync(tmp)
 }
})().catch(e=>{console.error(e);process.exitCode=1})
