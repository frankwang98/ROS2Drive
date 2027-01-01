'use strict';
// Asyncify may suspend main before callMain returns. Only C++ completion
// callbacks indicate completion; never parse an in-progress recording file.
self.onmessage=async e=>{
  let terminal=false, count=0;
  const fail=error=>{if(!terminal){terminal=true;self.postMessage({error:String(error)});}};
  try{
    const version=new URL(self.location.href).searchParams.get('v')||'dev';
    importScripts('simulator.js?v='+encodeURIComponent(version));
    const m=await createSimulator({
      locateFile:(path,prefix)=>prefix+path+'?v='+encodeURIComponent(version),
      print:()=>{},
      printErr:s=>self.postMessage({log:s}),
      onAbort:fail,
      onFailure:fail,
      onFrame:s=>{
        if(terminal)return;
        try{
          const frame=JSON.parse(s);
          if(!Number.isFinite(frame.t)||!Number.isFinite(frame.pose?.x)||!Number.isFinite(frame.pose?.y)||!Number.isFinite(frame.pose?.yaw)||!Number.isFinite(frame.speed)||!Number.isFinite(frame.steering))throw Error('Non-finite runtime state');
          count++;
          self.postMessage({frame});
        }catch(err){fail('Frame '+(count+1)+': '+err.message);}
      },
      onDone:()=>{
        if(terminal)return;
        if(e.data.mvp ? (count<1||count>e.data.steps) : count!==e.data.steps){fail('Incomplete simulation: '+count+' / '+e.data.steps+' frames');return;}
        terminal=true;self.postMessage({done:true});
      }
    });
    m.FS.writeFile('/custom.map',e.data.text);
    const args=['--scenario',e.data.scene,'--map','/custom.map','--steps',String(e.data.steps),'--output','/recording.json'];
    if(e.data.mvp) args.push('--mvp','--fault',e.data.fault||'none');
    await m.callMain(args);
  }catch(err){fail(err);}
};
