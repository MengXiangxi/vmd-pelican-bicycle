source pelican_bicycle_multiframe.tcl
display resize 1200 900
render TachyonInternal view_3quarter.tga
display resetview
scale by 1.25
render TachyonInternal view_side.tga
display resetview
rotate y by -52
rotate x by 18
scale by 1.22
render TachyonInternal view_front3q.tga
exit
