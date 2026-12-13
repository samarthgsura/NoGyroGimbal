// Builds the single-file simulator: inlines src/engine.js into src/ui.html -> starforge_sil.html
const fs = require('fs'), path = require('path');
const dir = __dirname;
const engine = fs.readFileSync(path.join(dir, 'src', 'engine.js'), 'utf8');
const meshes = fs.readFileSync(path.join(dir, 'src', 'meshes.js'), 'utf8');
const ui = fs.readFileSync(path.join(dir, 'src', 'ui.html'), 'utf8');
if (engine.includes('</script') || meshes.includes('</script')) throw new Error('a script contains </script');
if (!ui.includes('/*@@ENGINE@@*/') || !ui.includes('/*@@MESHES@@*/')) throw new Error('placeholder not found');
const out = ui.replace('/*@@MESHES@@*/', () => meshes).replace('/*@@ENGINE@@*/', () => engine);
fs.writeFileSync(path.join(dir, 'starforge_sil.html'), out);
console.log('wrote starforge_sil.html', out.length, 'bytes');
