import com.neuronrobotics.bowlerstudio.creature.ICadGenerator
import com.neuronrobotics.bowlerstudio.creature.MobileBaseCadManager
import com.neuronrobotics.bowlerstudio.physics.TransformFactory
import com.neuronrobotics.bowlerstudio.vitamins.Vitamins
import com.neuronrobotics.sdk.addons.kinematics.DHLink
import com.neuronrobotics.sdk.addons.kinematics.DHParameterKinematics
import com.neuronrobotics.sdk.addons.kinematics.MobileBase
import com.neuronrobotics.sdk.addons.kinematics.math.TransformNR

import eu.mihosoft.vrl.v3d.CSG
import eu.mihosoft.vrl.v3d.Cube
import eu.mihosoft.vrl.v3d.Cylinder
import eu.mihosoft.vrl.v3d.Sphere
import javafx.scene.transform.Affine


class myCadGen implements ICadGenerator{

	final double SERVOhORNCIRCLERad = 12
	final double SERVOhORNCIRCLERHeight = 9
	CSG mountKeepaway = new Cylinder(SERVOhORNCIRCLERad-2,SERVOhORNCIRCLERad-2, SERVOhORNCIRCLERHeight,64).toCSG().toZMin()
	
	eu.mihosoft.vrl.v3d.parametrics.CSGDatabaseInstance csgdb;
	double offsetFromLinkToMounts = 30
	public myCadGen(eu.mihosoft.vrl.v3d.parametrics.CSGDatabaseInstance db) {
		csgdb=db;
	}
	private ArrayList<CSG> placedVitamins(def vitamins, Affine manipulator, TransformNR offset = new TransformNR(), boolean wireFrame = true, double servoRotation = 90) {
		// Bake poses into geometry; CaDoodle creates fresh meshes without mesh-only offsets
		return vitamins.collect { vitamin ->
			CSG origin = MobileBaseCadManager.vitaminMakeCSG(csgdb, vitamin)
			if (vitamin.getType() == "hobbyServo")
				origin = origin.rotz(servoRotation)
			CSG placed = origin.transformed(TransformFactory.nrToCSG(vitamin.getLocation()))
				.transformed(TransformFactory.nrToCSG(offset))
			placed.syncProperties(csgdb, origin)
			placed.setIsWireFrame(wireFrame)
			placed.setManipulator(manipulator)
			return placed
		}
	}
	private CSG hornMount(def hornVitamin, TransformNR offset, Affine manipulator) {
		CSG horn = MobileBaseCadManager.vitaminMakeCSG(csgdb, hornVitamin)
		CSG mount = new Cylinder(SERVOhORNCIRCLERad,SERVOhORNCIRCLERad, SERVOhORNCIRCLERHeight,64).toCSG().toZMin()
			.difference(horn.intersect(mountKeepaway))
			.transformed(TransformFactory.nrToCSG(hornVitamin.getLocation()))
			.transformed(TransformFactory.nrToCSG(offset))
		mount.setManipulator(manipulator)
		return mount
	}
	private CSG footWithRod(DHLink link, Affine manipulator) {
		double linkLength = Math.abs(link.getR())
		if (offsetFromLinkToMounts < 0 || offsetFromLinkToMounts >= linkLength)
			throw new IllegalArgumentException("offsetFromLinkToMounts must be nonnegative and less than the final link length")

		CSG rod = new Cylinder(5, linkLength - offsetFromLinkToMounts).toCSG().toZMin()
			.roty(90)
		CSG foot = new Sphere(7.5).toCSG().union(rod)
		foot.setManipulator(manipulator)
		return foot
	}
	@Override
	public ArrayList<CSG> generateCad(DHParameterKinematics d, int i) {
		def conf = d.getLinkConfiguration(i)
		double servoRotation = i == 1 ? 180 : 90
		def servo = Vitamins.getConfiguration(conf.getElectroMechanicalType(), conf.getElectroMechanicalSize())
		double halfHeight = servo.servoShaftSideHeight / 2
		conf.getElectroMechanicalVitamin().getLocation().setZ(
			halfHeight - servo.bottomOfFlangeToTopOfBody + servo.flangeThickness)
		conf.getShaftVitamin().getLocation().setZ(halfHeight)
		MobileBaseCadManager manager  = MobileBaseCadManager.get(csgdb,d.getLinkConfiguration(i));
		TransformNR offset = d.getDHStep(i).inverse();
		
		ArrayList<CSG> back =[]

		Affine lastLinkAffine = i==0? d.getRootListener() :d.getListener(i-1);
		Affine manipulator = d.getListener(i);
		
		if(manager!=null) {
			back.addAll(placedVitamins(d.getAbstractLink(i).getOriginVitamins(),
				manipulator,offset,false,servoRotation));
			back.addAll(placedVitamins(d.getAbstractLink(i).getDefaultVitamins(),
				manipulator,new TransformNR(),false,servoRotation));
			back.addAll(placedVitamins(d.getAbstractLink(i).getPreviousLinkVitamins(),
				lastLinkAffine,new TransformNR(),false,servoRotation));
		}else{
			println "No manager found for "+d.getScriptingName()+" "+i
		}
		for(CSG c:back) {
			c.getStorage().set("no-physics",true)
		}
		if(manager!=null) {
			back.addAll(placedVitamins(d.getAbstractLink(i).getOriginVitamins(),
				manipulator,offset,true,servoRotation));
			back.addAll(placedVitamins(d.getAbstractLink(i).getDefaultVitamins(),
				manipulator,new TransformNR(),true,servoRotation));
			back.addAll(placedVitamins(d.getAbstractLink(i).getPreviousLinkVitamins(),
				lastLinkAffine,new TransformNR(),true,servoRotation));
		}
		for(CSG c:back) {
			if( c!=null) {
				c.setManufacturing({return null})
				c.setIsHole(true);
			}
		}
		back.add(hornMount(conf.getShaftVitamin(), offset, manipulator))
		if (i == d.getNumberOfLinks() - 1) {
			back.add(footWithRod(d.getChain().getLinks().get(i), manipulator))
		}
		return back;
	}

	@Override
	public ArrayList<CSG> generateBody(MobileBase b) {
		ArrayList<CSG> back =[]
		back.addAll(placedVitamins(b.getVitamins(),b.getRootListener(),new TransformNR(),false));
		for(CSG c:back) {
			c.getStorage().set("no-physics",true)
		}
		back.addAll(placedVitamins(b.getVitamins(),b.getRootListener()));
		for(CSG c:back) {
			c.setManufacturing({return null})
		}
		for(DHParameterKinematics kin:b.getAllDHChains()) {
			CSG limbRoot =new Cube(1).toCSG()
			limbRoot.setManipulator(kin.getRootListener())
			back.add(limbRoot)

		}
		return back;
	}
	
	
}

return new myCadGen(csgdb)


