// Local Chrome, Playwright, esbuild and FFmpeg. The input video is never read.
const fs=require('fs'),path=require('path'),os=require('os'),url=require('url')
const {execFileSync}=require('child_process'),{chromium}=require('playwright')
const temp=fs.mkdtempSync(path.join(os.tmpdir(),'cell-'))
const env=process.env
const images=process.argv.slice(2).map(Number)
const fonts=env.FONT_DIR||'/usr/share/fonts/truetype/dejavu'
const base64=name=>fs.readFileSync(name).toString('base64')
const asset=name=>path.join(__dirname,name)
async function main(){
 let browser
 try{
  const data=env.WORKCELL_CACHE?fs.readFileSync(env.WORKCELL_CACHE,'utf8'):
      execFileSync(env.PYTHON||'python3',['-B',asset('prepare.py')],{maxBuffer:32000000,encoding:'utf8'})
  const script=path.join(temp,'main.js')
  if(env.ESBUILD)execFileSync(env.ESBUILD,[asset('scene.js'),'--bundle','--minify','--outfile='+script])
  else require('esbuild').buildSync({entryPoints:[asset('scene.js')],bundle:true,minify:true,outfile:script})
  const css=['DejaVuSans.ttf','DejaVuSans-Bold.ttf'].map((file,i)=>
      '@font-face{font-family:Panels;font-weight:'+(i?700:400)+';src:url(data:font/ttf;base64,'+base64(path.join(fonts,file))+')}').join('')
  const main=path.join(temp,'index.html')
  fs.writeFileSync(main,'<!doctype html><meta charset="utf-8"><style>'+css+'</style><script>window.input='+data+'</script><script src="main.js"></script>')
  const args=['--enable-gpu','--ignore-gpu-blocklist','--disable-renderer-backgrounding','--disable-background-timer-throttling']
  if(process.platform==='darwin')args.push('--use-angle=metal')
  browser=await chromium.launch({headless:true,executablePath:env.CHROME||(process.platform==='darwin'?'/Applications/Google Chrome.app/Contents/MacOS/Google Chrome':undefined),args})
  const page=await browser.newPage()
  page.on('pageerror',e=>console.error(String(e)))
  page.on('console',m=>console.log(m.text().slice(0,200)))
  await page.goto(url.pathToFileURL(main).href)
  await page.evaluate(()=>window.ready)
  if(images.length){
   for(const frame of images){
    const jpg=await page.evaluate(k=>{window.draw(k);return window.out.toDataURL('image/jpeg',.97).split(',')[1]},frame)
    fs.writeFileSync(path.join(env.PREVIEW||os.tmpdir(),'workcellR'+frame+'.jpg'), Buffer.from(jpg,'base64'))
   }
   return
  }
  const stream=path.join(temp,'frames.h264')
  await page.evaluate(()=>window.start())
  for(let i=1616;i<2373;i+=20){
    const [n,b64]=await page.evaluate(([a,b])=>window.capture(a,b),[i,Math.min(i+20,2373)])
    if(n!==Math.min(20,2373-i))throw Error('Frame mismatch '+i)
    fs.appendFileSync(stream,Buffer.from(b64,'base64'))
    if((i-1616)%100===0)console.log('frame',i)
  }
  execFileSync(env.FFMPEG||'ffmpeg',['-v','error','-y','-fflags','+genpts','-r','30','-f','h264','-i',stream,'-c:v','copy','-movflags','+faststart',env.WORKCELL_OUT||asset('workcell.mp4')])
 }finally{
  if(browser)await browser.close()
  for(const f of fs.readdirSync(temp))fs.unlinkSync(path.join(temp,f))
  fs.rmdirSync(temp)
 }
}
main().catch(e=>{console.error(e);process.exitCode=1})

