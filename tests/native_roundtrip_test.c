#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include "src/native/pm_geometry.h"
int main(void) {
 PmDocument *d=pm_create_document(), *r; uint64_t a,b,c, ids[3], line, spline, rel; size_t n=0; void *buf;
 if(!d) return 1;
 a=pm_add_point(d,0,0); b=pm_add_point(d,10,0); c=pm_add_point(d,10,10);
 line=pm_add_line(d,a,b); ids[0]=a;ids[1]=b;ids[2]=c; spline=pm_add_spline_range(d,ids,3,0.25,1.75);
 rel=pm_add_constraint(d,2,0,0,line,0,0);
 if(!a||!b||!c||!line||!spline||!rel) return 2;
 if(!pm_document_serialize(d,NULL,0,&n)) return 3;
 buf=malloc(n); if(!buf) return 4;
 if(!pm_document_serialize(d,buf,n,&n)) return 5;
 r=pm_document_deserialize(buf,n); if(!r) return 6;
 { uint64_t p=0,k=0,q=0; PmCurveInfo ci; PmConstraintInfo qi;
   if(!pm_get_point_count(r,&p)||!pm_get_curve_count(r,&k)||!pm_get_constraint_count(r,&q)) return 7;
   if(p!=3||k!=2||q!=1) return 8;
   if(!pm_get_curve(r,1,&ci)||ci.id!=spline||ci.kind!=5) return 9;
   if(!pm_get_constraint(r,0,&qi)||qi.id!=rel||qi.curve_a!=line) return 10;
 }
 pm_destroy_document(r);pm_destroy_document(d);free(buf);puts("roundtrip ok");return 0;
}
