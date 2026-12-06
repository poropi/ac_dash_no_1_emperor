// Local BVH for repeated, double-precision triangle/triangle clearance queries.
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numeric>
#include <vector>

using V = std::array<double,3>;
using T = std::array<V,3>;
struct Box { V lo, hi; };
struct Node { Box box; int first, last, left=-1, right=-1; };

static V sub(V a,V b) { return {a[0]-b[0],a[1]-b[1],a[2]-b[2]}; }
static double dot(V a,V b) { return a[0]*b[0]+a[1]*b[1]+a[2]*b[2]; }
static V cross(V a,V b) { return {a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]}; }
static Box empty_box() { double inf=std::numeric_limits<double>::infinity(); return {{inf,inf,inf},{-inf,-inf,-inf}}; }
static void include(Box &box,V p) { for(int k=0;k<3;k++){box.lo[k]=std::min(box.lo[k],p[k]);box.hi[k]=std::max(box.hi[k],p[k]);} }
static double span(Box b) { V s=sub(b.hi,b.lo); return *std::max_element(s.begin(),s.end()); }
static double box_distance(Box a,Box b) {
    double sum=0;
    for(int k=0;k<3;k++){
        double d=std::max({0.,a.lo[k]-b.hi[k],b.lo[k]-a.hi[k]}); sum+=d*d;
    }
    return sum;
}
struct Tree {
    std::vector<T> tris;
    std::vector<Box> bounds;
    std::vector<int> ids;
    std::vector<Node> nodes;
    Tree(const double *xyz,int n):tris(n),bounds(n),ids(n) {
        std::iota(ids.begin(),ids.end(),0);
        for(int i=0;i<n;i++){
            bounds[i]=empty_box();
            for(int j=0;j<3;j++){
                for(int k=0;k<3;k++) tris[i][j][k]=*xyz++;
                include(bounds[i],tris[i][j]);
            }
        }
        build(0,n);
    }
    int build(int first,int last) {
        Box bb=empty_box();
        for(int j=first;j<last;j++){include(bb,bounds[ids[j]].lo);include(bb,bounds[ids[j]].hi);}
        int nr=nodes.size();
        nodes.push_back({bb,first,last});
        if(last-first>6) {
            V ext=sub(bb.hi,bb.lo);
            int k=std::max_element(ext.begin(),ext.end())-ext.begin();
            int middle=(first+last)/2;
            std::nth_element(ids.begin()+first,ids.begin()+middle,ids.begin()+last,[&](int i,int j){
                return bounds[i].lo[k]+bounds[i].hi[k]<bounds[j].lo[k]+bounds[j].hi[k];});
            int left=build(first,middle),right=build(middle,last);
            nodes[nr].left=left; nodes[nr].right=right;
        }
        return nr;
    }
};

static double point_edge(V p,V a,V b) {
    V edge=sub(b,a),delta=sub(p,a);
    double t=std::clamp(dot(delta,edge)/std::max(dot(edge,edge),1.e-32),0.,1.);
    for(int k=0;k<3;k++) delta[k]-=edge[k]*t;
    return dot(delta,delta);
}
static double point_tri(V p,const T &t) {
    V e=sub(t[1],t[0]),f=sub(t[2],t[0]),delta=sub(p,t[0]),n=cross(e,f);
    double nn=dot(n,n);
    if(nn>1.e-36){
        double u=dot(cross(delta,f),n),v=dot(cross(e,delta),n);
        if(u>=0 && v>=0 && u+v<=nn){double d=dot(delta,n);return d*d/nn;}
    }
    return std::min({point_edge(p,t[0],t[1]),point_edge(p,t[1],t[2]),point_edge(p,t[2],t[0])});
}
// Segment pierces the triangle interior or its boundary. Coplanar crossings are
// covered by the vertex/face and edge/edge cases in triangle_distance.
static bool pierces(V a,V b,const T &t) {
    V e=sub(t[1],t[0]),f=sub(t[2],t[0]),d=sub(b,a),p=cross(d,f);
    double det=dot(e,p);
    if(std::abs(det)<1.e-25) return false;
    V offset=sub(a,t[0]),q=cross(offset,e);
    double u=dot(offset,p)/det,v=dot(d,q)/det,s=dot(f,q)/det;
    return u>=0 && v>=0 && u+v<=1 && s>=0 && s<=1;
}
static double triangle_distance(const T &a,const T &b) {
    double best=std::numeric_limits<double>::infinity();
    for(int i=0;i<3;i++){
        if(pierces(a[i],a[(i+1)%3],b) || pierces(b[i],b[(i+1)%3],a)) return 0.;
        best=std::min({best,point_tri(a[i],b),point_tri(b[i],a)});
        for(int j=0;j<3;j++){
            V u=sub(a[(i+1)%3],a[i]),v=sub(b[(j+1)%3],b[j]),n=cross(u,v),w=sub(b[j],a[i]);
            double denom=dot(n,n);
            if(denom<=1.e-34) continue;
            double s=dot(cross(w,v),n),t=dot(cross(w,u),n);
            if(s>0 && s<denom && t>0 && t<denom) {double d=dot(w,n);best=std::min(best,d*d/denom);}
        }
    }
    return best;
}
struct Query {
    const Tree &a,&b;
    double best=std::numeric_limits<double>::infinity();
    int ia=-1,ib=-1;
    void visit(int i,int j) {
        auto &x=a.nodes[i],&y=b.nodes[j];
        if(box_distance(x.box,y.box)>=best) return;
        if(x.left==-1 && y.left==-1){
            for(int k=x.first;k<x.last;k++) for(int l=y.first;l<y.last;l++){
                int m=a.ids[k],n=b.ids[l];
                if(box_distance(a.bounds[m],b.bounds[n])>=best) continue;
                double ds=triangle_distance(a.tris[m],b.tris[n]);
                if(ds<best){best=ds;ia=m;ib=n;}
            }
            return;
        }
        int i1=i,i2=i,j1=j,j2=j;
        if(y.left==-1 || (x.left!=-1 && span(x.box)>span(y.box))){i1=x.left;i2=x.right;}
        else {j1=y.left;j2=y.right;}
        double d1=box_distance(a.nodes[i1].box,b.nodes[j1].box),d2=box_distance(a.nodes[i2].box,b.nodes[j2].box);
        if(d2<d1){visit(i2,j2);visit(i1,j1);}else{visit(i1,j1);visit(i2,j2);}
    }
};
extern "C" void *make_tree(const double *tri,int n) {return new Tree(tri,n);}
extern "C" void free_tree(Tree *t) {delete t;}
extern "C" double gap(const Tree *a,const Tree *b,int *face_ids) {
    Query q{*a,*b}; q.visit(0,0); face_ids[0]=q.ia;face_ids[1]=q.ib;return std::sqrt(q.best);
}
