import re, sys
from xml.etree import ElementTree as ET
doc = ET.parse('/home/orin/LSS_02/libs/src/mavlink/package.xml')
ver = doc.find('version').text
if re.match(r'\d+\.\d+\.\d+', ver):
    sys.stdout.write(ver)
else:
    sys.stderr.write('Version format error.\n')
    sys.exit(1)
