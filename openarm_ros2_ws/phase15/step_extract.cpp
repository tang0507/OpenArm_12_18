// Read assembly occurrence transforms, analytic B-rep mass properties at unit
// density, and local meshes. All coordinates are in OCCT system mm.
#include <Bnd_Box.hxx>
#include <gp_Cylinder.hxx>
#include <STEPCAFControl_Reader.hxx>
#include <Interface_Static.hxx>
#include <TDocStd_Document.hxx>
#include <TDataStd_Name.hxx>
#include <XCAFDoc_DocumentTool.hxx>
#include <XCAFDoc_MaterialTool.hxx>
#include <XCAFDoc_ShapeTool.hxx>
#include <TDF_Tool.hxx>
#include <BRepBndLib.hxx>
#include <BRepGProp.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <GProp_GProps.hxx>
#include <StlAPI_Writer.hxx>
#include <fstream>
#include <iomanip>
#include <set>
#include <string>
#include <iostream>
using namespace std;
using ST=XCAFDoc_ShapeTool;
ofstream tree, cylinders;
set<int> done;

string name(const TDF_Label& l) {
    Handle(TDataStd_Name) a;
    if(!l.FindAttribute(TDataStd_Name::GetID(),a)) return "";
    return TCollection_AsciiString(a->Get(),'?').ToCString();
}

void walk(const TDF_Label& label, string path, TopLoc_Location parent) {
    TDF_Label def=label;
    if(ST::IsReference(label)) ST::GetReferredShape(label,def);
    TopLoc_Location loc=parent*ST::GetLocation(label);
    auto tr=loc.Transformation();
    TDF_LabelSequence children;
    ST::GetComponents(def,children);
    path += "/" + name(label);
    tree<<def.Tag()<<'\t'<<name(def)<<'\t'<<path<<'\t'<<children.Length();
    for(int i=1;i<=3;i++)for(int j=1;j<=4;j++) tree<<'\t'<<tr.Value(i,j);
    if(children.Length()) {
        tree<<'\n';
        for(int i=1;i<=children.Length();i++) walk(children.Value(i),path,loc);
        return;
    }
    auto shape=ST::GetShape(def);
    GProp_GProps gp;
    BRepGProp::VolumeProperties(shape,gp);
    auto cog=gp.CentreOfMass();
    auto m=gp.MatrixOfInertia();
    Bnd_Box box;
    BRepBndLib::AddOptimal(shape.Located(loc),box,false,false);
    double a,b,c,d,e,f;
    box.Get(a,b,c,d,e,f);
    for(double v:{a,b,c,d,e,f,gp.Mass(),cog.X(),cog.Y(),cog.Z(),XCAFDoc_MaterialTool::GetDensityForShape(def)})
        tree<<'\t'<<v;
    for(int i=1;i<=3;i++)for(int j=1;j<=3;j++)tree<<'\t'<<m.Value(i,j);
    tree<<'\n';
    if(!done.insert(def.Tag()).second) return;
    for(TopExp_Explorer ex(shape,TopAbs_FACE);ex.More();ex.Next()){
        auto face=TopoDS::Face(ex.Current());
        BRepAdaptor_Surface surface(face);
        if(surface.GetType()!=GeomAbs_Cylinder) continue;
        auto cyl=surface.Cylinder();
        auto p=cyl.Location(); auto z=cyl.Axis().Direction();
        cylinders<<def.Tag()<<'\t'<<cyl.Radius();
        for(double v:{p.X(),p.Y(),p.Z(),z.X(),z.Y(),z.Z()})cylinders<<'\t'<<v;
        cylinders<<'\n';
    }
    BRepMesh_IncrementalMesh mesher(shape,.10,false,.22,false);
    StlAPI_Writer stl; stl.ASCIIMode()=false;
    if(!stl.Write(shape,(to_string(def.Tag())+".stl").c_str()))
        cerr<<"No mesh for "<<name(def)<<endl;
}

int main(int argc,char** argv) {
    if(argc!=2)return 2;
    STEPCAFControl_Reader reader;
    Interface_Static::SetCVal("xstep.cascade.unit","MM");
    reader.SetNameMode(true);reader.SetMatMode(true);
    Handle(TDocStd_Document) doc=new TDocStd_Document("BinXCAF");
    if(reader.ReadFile(argv[1])!=IFSelect_RetDone||!reader.Transfer(doc))return 3;
    TDF_LabelSequence roots;
    XCAFDoc_DocumentTool::ShapeTool(doc->Main())->GetFreeShapes(roots);
    tree.open("tree.tsv");cylinders.open("cylinders.tsv");
    tree<<setprecision(16);cylinders<<setprecision(16);
    for(int i=1;i<=roots.Length();i++)walk(roots.Value(i),"",TopLoc_Location());
    cout<<"roots "<<roots.Length()<<" parts "<<done.size()<<endl;
}
