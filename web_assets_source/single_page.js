/* Inline tools retain their own state, with one shared request queue. */
(() => {
  const routes = {'/':'match','/s3':'match','/s3/goal':'low','/s3/hpatrol':'high','/s3/beacon':'beacon','/s3/mission':'mission','/s3/auto':'pickup','/s3/cam':'camera','/s3/log':'logs'};
  const hosts = [...document.querySelectorAll('[data-tool-url]')];
  let loadChain = Promise.resolve();
  window.T19GoSection = key => {
    if(window.T19Drive?.holding) window.T19Drive.stop('Leaving manual driving.');
    const section=document.getElementById('view-'+key);
    if(!section) return;
    history.replaceState(null,'','#view-'+key);
    section.scrollIntoView({behavior:'smooth'});
    const host=section.querySelector('[data-tool-url]');if(host)load(host);
  };
  document.addEventListener('click',event=>{
    const a=event.target.closest('a[href]');if(!a)return;
    const u=new URL(a.href,location.href), key=routes[u.pathname.replace(/\/$/,'')||'/'];
    if(key&&!u.search){event.preventDefault();window.T19GoSection(key);}
  });
  function bridge(){
    window.fetch=(input,init={})=>{
      if(init.body && Object.prototype.toString.call(init.body)==='[object URLSearchParams]')init={...init,body:String(init.body)};
      return parent.fetch(typeof input==='string'?new URL(input,parent.location.href).href:input,init);
    };
    window.T19Transport=parent.T19Transport;
    const routes={'/':'match','/s3':'match','/s3/goal':'low','/s3/hpatrol':'high','/s3/beacon':'beacon','/s3/mission':'mission','/s3/auto':'pickup','/s3/cam':'camera','/s3/log':'logs'};
    document.addEventListener('click',event=>{
      const a=event.target.closest('a[href]');if(!a)return;
      const u=new URL(a.getAttribute('href'),parent.location.href), key=routes[u.pathname.replace(/\/$/,'')||'/'];
      if(key&&!u.search){event.preventDefault();parent.T19GoSection(key);}
      else if(/\/(csv|log)$/.test(u.pathname)){a.setAttribute('download','');}
    });
    document.addEventListener('click',event=>{if(parent.T19Stopping&&event.target.closest('button')){event.preventDefault();event.stopImmediatePropagation();}},true);
    window.T19Pause=()=>{
      const c=document.getElementById('live');if(c?.checked){c.checked=false;c.dispatchEvent(new Event('change'));}
      const rec=document.getElementById('recBtn');if(rec?.classList.contains('on')&&typeof toggleRec==='function')toggleRec();
      const liveButton=document.getElementById('liveBtn');if(liveButton?.classList.contains('on')&&typeof toggleLive==='function')toggleLive();
    };
    window.addEventListener('DOMContentLoaded',()=>{
      const css=document.createElement('style');
      css.textContent='html,body{min-height:0!important;height:auto!important;overflow-x:hidden}body{box-sizing:border-box;width:100%;max-width:none;margin:0;padding:20px}body>main{max-width:1050px;margin:0 auto}canvas{max-width:100%;height:auto}pre{overflow-wrap:anywhere}button,input,select{max-width:100%}table{max-width:100%}@media(max-width:650px){body{padding:10px;font-size:13px}.row{flex-wrap:wrap}button{white-space:normal}}';
      document.head.append(css);
      const feedback=document.getElementById('request-feedback');if(feedback)feedback.textContent='Controls are embedded here. STOP ALL stays at the bottom of the main page.';
      function size(){if(frameElement)frameElement.style.height=Math.ceil(document.body.getBoundingClientRect().height+32)+'px';}
      new ResizeObserver(size).observe(document.body);size();
    });
  }
  window.T19PauseTools=()=>{for(const h of hosts)h.querySelector('iframe')?.contentWindow?.T19Pause?.();};
  function load(host){
    if(host.dataset.loading||host.dataset.loaded)return;
    host.dataset.loading='1';
    loadChain=loadChain.catch(()=>{}).then(async()=>{
      if(window.T19Stopping){delete host.dataset.loading;return;}
      const message=host.querySelector('.tool-loading'),button=host.querySelector('.load-tool');
      message.textContent='Loading controls...';button.disabled=true;
      try{
        const response=await fetch(host.dataset.toolUrl);const text=await response.text();
        const frame=document.createElement('iframe');frame.title=host.closest('section').querySelector('h2').textContent.trim();
        const ready=new Promise(resolve=>frame.addEventListener('load',resolve,{once:true}));
        // Prepend the bridge so the tool shares the parent's fetch before it starts.
        frame.srcdoc=text.replace(/(<html\b[^>]*>)/i,'$1<script>('+bridge.toString()+')();<\/script>');
        host.append(frame);await ready;host.classList.add('loaded');message.hidden=true;button.hidden=true;host.dataset.loaded='1';
        // Let the tool's initial status request finish before loading the next tool.
        while(window.T19Transport.busy)await new Promise(r=>setTimeout(r,60));
      }catch(error){message.textContent='Could not load this section: '+error.message;button.disabled=false;button.textContent='Retry';}
      finally{delete host.dataset.loading;}
    });
  }
  const observer=new IntersectionObserver(entries=>{for(const e of entries)if(e.isIntersecting)load(e.target);},{rootMargin:'100px 0px'});
  for(const host of hosts){observer.observe(host);host.querySelector('.load-tool').onclick=()=>load(host);}
  // Exposed only for offline validation; the UI itself uses scrolling and the menu.
  window.T19Workspace={loadAll:async()=>{hosts.forEach(load);await loadChain;},routes};
  const start=location.hash.replace(/^#(?:view-)?/,'');if(start&&document.getElementById('view-'+start))setTimeout(()=>window.T19GoSection(start),0);
})();
