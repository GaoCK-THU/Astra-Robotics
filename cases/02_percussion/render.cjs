const fs=require('fs'),path=require('path'),{spawnSync}=require('child_process')
const {chromium}=require('playwright')
const output=__dirname
const tmp=fs.mkdtempSync(path.join(__dirname,'.render-'))
process.chdir(__dirname)
function run(cmd,args){const s=spawnSync(cmd,args,{stdio:'inherit'});if(s.status!==0) throw s.error||Error(cmd+' failed')}
;(async()=>{
  let browser
  try{
    run(process.env.ESBUILD||'esbuild',['main.js','--bundle','--loader:.png=dataurl','--outfile='+tmp+'/bundle.js'])
    fs.writeFileSync(tmp+'/view.html','<!doctype html><meta charset="utf-8"><script src="bundle.js"></script>')
    const mac=process.platform==='darwin'
    browser=await chromium.launch({headless:true,executablePath:process.env.CHROME||(mac?'/Applications/Google Chrome.app/Contents/MacOS/Google Chrome':undefined),args:['--enable-gpu','--ignore-gpu-blocklist','--disable-renderer-backgrounding','--disable-background-timer-throttling','--enable-unsafe-swiftshader','--disable-backgrounding-occluded-windows','--use-angle='+(mac?'metal':'vulkan')]})
    const page=await browser.newPage({viewport:{width:1280,height:720},deviceScaleFactor:1})
    page.on('console',m=>console.log(m.type(),m.text().slice(0,500)))
    page.on('pageerror',e=>console.log(e.stack))
    await page.goto('file://'+tmp+'/view.html')
    await page.evaluate(async()=>{if(window.ready)await window.ready})
    const stamp=Date.now()
    if(process.env.TESTCAM){
       const vals=JSON.parse(fs.readFileSync(process.env.TESTCAM,'utf8'))
       for(let n=0;n<vals.length;n++){
        const pic=await page.evaluate(([a,i,v])=>{window.rigCameras[a]=v;window.drawFrame(i);return film.toDataURL('image/jpeg',.86)},vals[n])
        fs.writeFileSync(path.join(process.env.PREVIEW,'pick'+n+'.jpg'),Buffer.from(pic.split(',')[1],'base64'))
       }
       return
    }
    if(process.argv.length>2){
      for(const i of process.argv.slice(2)){
        const pic=await page.evaluate(i=>{window.drawFrame(i);return film.toDataURL('image/jpeg',.96)},+i)
        const dir=process.env.PREVIEW||'evidence'
        fs.mkdirSync(dir,{recursive:true})
        fs.writeFileSync(path.join(dir,'frame'+i+'.jpg'),Buffer.from(pic.split(',')[1],'base64'))
      }
    }else{
      fs.mkdirSync(output,{recursive:true})
      await page.evaluate(()=>window.startCapture())
      for(let i=0;i<1680;i+=60){
        const frame=await page.evaluate(i=>window.capture(i,i+60),i)
        fs.appendFileSync(tmp+'/stream.h264',Buffer.from(frame,'base64'))
        if(i%120===0)console.log(i+60,Date.now()-stamp)
      }
      run(process.env.FFMPEG||'ffmpeg',['-v','error','-y','-fflags','+genpts','-r','60','-f','h264','-i',tmp+'/stream.h264','-i','coupled/room.wav','-c:a','aac','-b:a','256k','-c:v','copy','-movflags','+faststart',output+'/02.mp4'])
    }
    console.log('done',Date.now()-stamp)
  }finally{if(browser)await browser.close();fs.rmSync(tmp,{recursive:true,force:true})}
})()
