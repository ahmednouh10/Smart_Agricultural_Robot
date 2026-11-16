"""Remove the duplicate <a:pPr> pptxgenjs writes after the first run of a multi-run paragraph (schema-invalid)."""
import re, sys, zipfile, shutil, os
src = sys.argv[1]; tmp = src + ".tmp"
PPR = re.compile(r'<a:pPr\b[^>]*/>|<a:pPr\b[^>]*>.*?</a:pPr>', re.S)
def fix_par(m):
    body = m.group(1); k = body.find('<a:r>')
    if k < 0: return m.group(0)
    return '<a:p>' + body[:k] + PPR.sub('', body[k:]) + '</a:p>'
n = 0
with zipfile.ZipFile(src) as zi, zipfile.ZipFile(tmp, 'w', zipfile.ZIP_DEFLATED) as zo:
    for it in zi.infolist():
        data = zi.read(it.filename)
        if it.filename.startswith('ppt/slides/slide') and it.filename.endswith('.xml'):
            s = data.decode('utf8'); s2 = re.sub(r'<a:p>(.*?)</a:p>', fix_par, s, flags=re.S); n += s.count('<a:pPr') - s2.count('<a:pPr'); data = s2.encode('utf8')
        zo.writestr(it, data)
shutil.move(tmp, src); print('removed duplicate pPr:', n)
