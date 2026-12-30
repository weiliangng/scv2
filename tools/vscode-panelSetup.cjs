/* SCV2 operation module for the owner's installed Wireless Debug Panels helper.
 * Other workspaces retain their original setup module. No dashboard CPU control. */
const vscode=require('vscode');
const delay=ms=>new Promise(resolve=>setTimeout(resolve,ms));
module.exports=context=>{
  const folder=vscode.workspace.workspaceFolders?.find(f=>f.name==='scv2');
  if(!folder)return require('./panelSetup.robot.cjs')(context);
  return (async()=>{
    const report={started:new Date().toISOString(),trusted:vscode.workspace.isTrusted,stage:'starting',watches:[],views:[],errors:[]};
    const reportUri=vscode.Uri.joinPath(folder.uri,'.vscode','wireless-debug-panels-status.json');
    const save=()=>vscode.workspace.fs.writeFile(reportUri,Buffer.from(JSON.stringify(report,null,2)+'\n'));
    const cfg=JSON.parse(Buffer.from(await vscode.workspace.fs.readFile(vscode.Uri.joinPath(folder.uri,'.vscode','wireless-debug-ui.json'))).toString());
    let session=vscode.debug.activeDebugSession;let started=false;
    const frames=async()=>{try{return (await session.customRequest('stackTrace',{threadId:1,startFrame:0,levels:8})).stackFrames||[];}catch(_){return [];}};
    const stopped=async(predicate=()=>true)=>{
      for(let i=0;i<150;i++){
        const list=await frames();
        if(list.length&&list[0].name!=='cortex-debug-dummy'&&predicate(list[0]))return list;
        await delay(200);
      }
      throw Error('Timed out waiting for a stopped debug frame');
    };
    try{
      await save();
      if(!vscode.workspace.isTrusted)throw Error('Trust this SCV2 workspace before starting its debugger.');
      if(session&&session.workspaceFolder?.uri.toString()!==folder.uri.toString())throw Error('A different workspace owns the active debugger; no session was changed.');
      if(!session){
        report.stage='launching '+cfg.startConfiguration;await save();
        if(!await vscode.debug.startDebugging(folder,cfg.startConfiguration))throw Error('SCV2 debugger did not start');
        started=true;
        for(let i=0;i<100&&!session;i++){session=vscode.debug.activeDebugSession;if(!session)await delay(100);}
      }
      if(!session||session.type!=='cortex-debug')throw Error('Expected the SCV2 Cortex-Debug session');
      report.session=session.name;report.stage='waiting for debug stop';await save();
      if(started&&session.configuration.request==='launch'){
        report.initialFrame=(await stopped())[0];await save();
        await session.customRequest('continue',{threadId:1});await delay(1500);
        await session.customRequest('pause',{threadId:1});
      }else{
        const before=await frames();report.previouslyPaused=before.length>0&&before[0].name!=='cortex-debug-dummy';
        if(!report.previouslyPaused)await session.customRequest('pause',{threadId:1});
      }
      const stack=await stopped();report.frame=stack[0];report.stage='configuring views';await save();
      const commands=new Set(await vscode.commands.getCommands(true));
      await vscode.commands.executeCommand('workbench.view.debug');
      for(const command of ['workbench.debug.action.focusVariablesView','workbench.debug.action.focusCallStackView',
          'workbench.debug.action.focusBreakpointsView','workbench.debug.action.focusWatchView',
          'mcu-debug.peripheral-viewer.svd.focus','rtos-views.rtos.focus']){
        if(commands.has(command)){await vscode.commands.executeCommand(command);report.views.push(command);}
      }
      const seeded=new Set(context.workspaceState.get('scv2SeededWatches',[]));
      for(const expression of cfg.watches){
        try{
          const value=await session.customRequest('evaluate',{expression,context:'watch',frameId:stack[0].id});
          if(/^<.*(?:unable to create|not available|No symbol|error)/i.test(value.result||''))throw Error(value.result);
          if(!seeded.has(expression)){
            await vscode.commands.executeCommand('debug.addToWatchExpressions',{variable:{evaluateName:expression}});seeded.add(expression);
          }
          report.watches.push({expression,value:value.result,type:value.type,expandable:value.variablesReference>0});
        }catch(e){report.errors.push({expression,message:String(e)});}
      }
      await context.workspaceState.update('scv2SeededWatches',[...seeded]);
      await vscode.commands.executeCommand('workbench.action.debug.callStackTop');
      await vscode.commands.executeCommand('workbench.debug.action.focusWatchView');
      if(cfg.resumeAfterSetup&&(started||!report.previouslyPaused)){
        await session.customRequest('continue',{threadId:1});report.resumed=true;
      }
      report.ok=!report.errors.length;report.stage='complete';report.finished=new Date().toISOString();await save();
      vscode.window.showInformationMessage(`SCV2 debug setup: ${report.watches.length} watches. Pause to inspect; Stop debugging unlocks dashboard CLI.`);
    }catch(e){report.errors.push({message:String(e)});report.stage='failed';report.ok=false;await save();throw e;}
  })();
};
