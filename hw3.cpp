 /* **************************
 * CSCI 420
 * Assignment 3 Raytracer
 * Name: Adeline Zhang
 * *************************
*/

#ifdef WIN32
  #include <windows.h>
#endif

#if defined(WIN32) || defined(linux)
  #include <GL/gl.h>
  #include <GL/glut.h>
#elif defined(__APPLE__)
  #include <OpenGL/gl.h>
  #include <GLUT/glut.h>
#endif

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <limits>
#include <algorithm>
#include <iostream>
#include <cstring>
#include <memory>
#ifdef WIN32
  #define strcasecmp _stricmp
#endif

#include <imageIO.h>

#define MAX_TRIANGLES 20000
#define MAX_SPHERES 100
#define MAX_LIGHTS 100

#define SOFT_SHADOW_SAMPLES 16
#define LIGHT_RADIUS 0.5

char * filename = NULL;

// The different display modes.
#define MODE_DISPLAY 1
#define MODE_JPEG 2

int mode = MODE_DISPLAY;

// While solving the homework, it is useful to make the below values smaller for debugging purposes.
// The still images that you need to submit with the homework should be at the below resolution (640x480).
// However, for your own purposes, after you have solved the homework, you can increase those values to obtain higher-resolution images.
#define WIDTH 640
#define HEIGHT 480

// The field of view of the camera, in degrees.
#define fov 60.0

// Buffer to store the image when saving it to a JPEG.
unsigned char buffer[HEIGHT][WIDTH][3];

struct Vertex
{
  double position[3];
  double color_diffuse[3];
  double color_specular[3];
  double normal[3];
  double shininess;
};

struct Triangle
{
  Vertex v[3];
};

struct Sphere
{
  double position[3];
  double color_diffuse[3];
  double color_specular[3];
  double shininess;
  double radius;
};

struct Light
{
  double position[3];
  double color[3];
};

Triangle triangles[MAX_TRIANGLES];
Sphere spheres[MAX_SPHERES];
Light lights[MAX_LIGHTS];
double ambient_light[3];

int num_triangles = 0;
int num_spheres = 0;
int num_lights = 0;

void plot_pixel_display(int x,int y,unsigned char r,unsigned char g,unsigned char b);
void plot_pixel_jpeg(int x,int y,unsigned char r,unsigned char g,unsigned char b);
void plot_pixel(int x,int y,unsigned char r,unsigned char g,unsigned char b);
/*
void saveScreenshot(const char * prefix)
{
    int windowWidth = 1280;
    int windowHeight = 960;
  std::unique_ptr<unsigned char[]> screenshotData = std::make_unique<unsigned char[]>(windowWidth * windowHeight * 3);
  glReadPixels(0, 0, windowWidth, windowHeight, GL_RGB, GL_UNSIGNED_BYTE, screenshotData.get());

  ImageIO screenshotImg(windowWidth, windowHeight, 3, screenshotData.get());

  char filename[512];
  sprintf(filename, "%s%04d.jpg", prefix, frameCounter);
  frameCounter++;

  if (screenshotImg.save(filename, ImageIO::FORMAT_JPEG) == ImageIO::OK)
  {
      std::cout << "File " << filename << " saved successfully." << std::endl;
  }
  else std::cout << "Failed to save file " << filename << '.' << std::endl;
} */

//set up matrix functions
void normalize(double v[3])
{
    double len = sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
    if (len > 0)
    {
        v[0] /= len;
        v[1] /= len;
        v[2] /= len;
    }
}

double dot_product(const double a[3], const double b[3])
{
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

void cross_product(const double a[3], const double b[3], double result[3])
{
    result[0] = a[1] * b[2] - a[2] * b[1];
    result[1] = a[2] * b[0] - a[0] * b[2];
    result[2] = a[0] * b[1] - a[1] * b[0];
}

void add(const double a[3], const double b[3], double result[3])
{
    result[0] = a[0] + b[0];
    result[1] = a[1] + b[1];
    result[2] = a[2] + b[2];
}

void subtract(const double a[3], const double b[3], double result[3])
{
    result[0] = a[0] - b[0];
    result[1] = a[1] - b[1];
    result[2] = a[2] - b[2];
}

void scale (double v[3], double scale)
{
    v[0] *= scale;
    v[1] *= scale;
    v[2] *= scale;
}

struct Ray
{
    double origin[3];
    double direction[3];
};

struct Intersection
{
    bool hit;
    double t;
    double point[3];
    double normal[3];
    double color_diffuse[3];
    double color_specular[3];
    double shininess;
};

bool sphere_intersection(const Ray& ray, const Sphere& sphere, double& t)
{
    double oc[3];
    subtract(ray.origin, sphere.position, oc);
    
    double a = dot_product(ray.direction, ray.direction);
    double b = 2.0 * dot_product(oc, ray.direction);
    double c = dot_product(oc, oc) - sphere.radius * sphere.radius;
    
    double discriminant = b * b - 4 * a * c;
    
    if (discriminant < 0)
    {
        return false;
    }
    
    double t_neg = (-b - sqrt(discriminant)) / (2.0 * a);
    double t_pos = (-b + sqrt(discriminant)) / (2.0 * a);
    
    if (t_neg > 0.001)
    {
        t = t_neg;
        return true;
    }
    else if (t_pos > 0.001)
    {
        t = t_pos;
        return true;
    }
    
    return false;
}

bool triangle_intersection(const Ray& ray, const Triangle& triangle, double& t, double& u, double& v)
{
    double edge1[3];
    double edge2[3];
    
    subtract(triangle.v[1].position, triangle.v[0].position, edge1);
    subtract(triangle.v[2].position, triangle.v[0].position, edge2);
    
    double normal[3];
    cross_product(edge1, edge2, normal);
    normalize(normal);
    
    double d = -(dot_product(normal, triangle.v[0].position));
    
    double denominator = dot_product(normal, ray.direction);
    if (fabs(denominator) < 0.00001)
    {
        //ray is parallel to plane with no intersection
        return false;
    }
    
    double numerator = -(dot_product(normal, ray.origin) + d);
    t = numerator / denominator;
    
    if ( t < 0.001)
    {
        return false;
    }
    
    double intersection[3];
    intersection[0] = ray.origin[0] + t * ray.direction[0];
    intersection[1] = ray.origin[1] + t * ray.direction[1];
    intersection[2] = ray.origin[2] + t * ray.direction[2];
    
    //check if intersection in within triangle
    // P = (1-u-v)*V0 + u*V1 + v*V2
    // P - V0 = u*(V1-V0) + v*(V2-V0)
    double n[3];
    subtract(intersection, triangle.v[0].position, n);
    
    double dot1a = dot_product(edge1, edge1);
    double dot1b = dot_product(edge1, edge2);
    double dot2a = dot_product(edge2, edge2);
    double dot1P = dot_product(edge1, n);
    double dot2P = dot_product(edge2, n);
    
    double inv_denominator = 1.0 / (dot1a * dot2a - dot1b * dot1b);
    u = (dot2a * dot1P - dot1b * dot2P) * inv_denominator;
    v = (dot1a * dot2P - dot1b * dot1P) * inv_denominator;
    
    if (u >= 0.0 && v >= 0.0 && (u + v) <= 1.0)
    {
        return true;
    }
    
    return false;
}

Intersection find_intersection(const Ray& ray)
{
    Intersection result;
    result.hit = false;
    result.t = std::numeric_limits<double>::max();
    
    for (int i = 0; i < num_spheres; i++)
    {
        double t;
        if (sphere_intersection(ray, spheres[i], t))
        {
            if (t < result.t)
            {
                result.hit = true;
                result.t = t;
                
                result.point[0] = ray.origin[0] + t * ray.direction[0];
                result.point[1] = ray.origin[1] + t * ray.direction[1];
                result.point[2] = ray.origin[2] + t * ray.direction[2];
                
                subtract(result.point, spheres[i].position, result.normal);
                
                for (int j = 0; j < 3; j ++)
                {
                    result.color_diffuse[j] = spheres[i].color_diffuse[j];
                    result.color_specular[j] = spheres[i].color_specular[j];
                }
                normalize(result.normal);
                result.shininess = spheres[i].shininess;
            }
        }
    }
    
    for (int i = 0; i < num_triangles; i++)
    {
        double t, u, v;
        if (triangle_intersection(ray, triangles[i], t, u, v))
        {
            if (t < result.t)
            {
                result.hit = true;
                result.t = t;
                
                result.point[0] = ray.origin[0] + t * ray.direction[0];
                result.point[1] = ray.origin[1] + t * ray.direction[1];
                result.point[2] = ray.origin[2] + t * ray.direction[2];
                
                double w = 1.0 - u - v;
                for (int j = 0; j < 3; j ++)
                {
                    result.normal[j] = w * triangles[i].v[0].normal[j] +
                                       u * triangles[i].v[1].normal[j] +
                                       v * triangles[i].v[2].normal[j];
                    
                    result.color_diffuse[j] = w * triangles[i].v[0].color_diffuse[j] +
                                              u * triangles[i].v[1].color_diffuse[j] +
                                              v * triangles[i].v[2].color_diffuse[j];
                    
                    result.color_specular[j] = w * triangles[i].v[0].color_specular[j] +
                                               u * triangles[i].v[1].color_specular[j] +
                                               v * triangles[i].v[2].color_specular[j];
                }
                normalize(result.normal);
                
                result.shininess = w * triangles[i].v[0].shininess +
                                      u * triangles[i].v[1].shininess +
                                      v * triangles[i].v[2].shininess;
            }
        }

    }
    return result;
}

void light_offset(int sample_index, int total_samples, double radius, double offset[3])
{
    int grid_size = (int) sqrt((double) total_samples);
    
    int x = sample_index % grid_size;
    int y = sample_index / grid_size;
    
    //map from 0 to 1
    double u = (2.0 * x / (grid_size - 1.0) - 1.0);
    double v = (2.0 * y / (grid_size - 1.0) - 1.0);
    
    u += 0.1 * ((double)rand() / RAND_MAX - 0.5) / grid_size;
    v += 0.1 * ((double)rand() / RAND_MAX - 0.5) / grid_size;
    
    offset[0] = u * radius;
    offset[1] = 0.0;
    offset[2] = v * radius;
}


double soft_shadows(const double point[3], const Light& light)
{
    int visible = 0;
    
    for (int j = 0; j < SOFT_SHADOW_SAMPLES; j ++)
    {
        Ray shadow;
        shadow.origin[0] = point[0];
        shadow.origin[1] = point[1];
        shadow.origin[2] = point[2];
        
        double light_sample[3];
        double offset[3];
        double light_normal[3] = {0, 1, 0};
        
        light_offset(j, SOFT_SHADOW_SAMPLES, LIGHT_RADIUS, offset);
        
        light_sample[0] = light.position[0] + offset[0];
        light_sample[1] = light.position[1] + offset[1];
        light_sample[2] = light.position[2] + offset[2];
        
        double light_direction[3];
        subtract(light_sample, point, light_direction);
        double distance = sqrt(dot_product(light_direction, light_direction));
        normalize(light_direction);
        
        shadow.direction[0] = light_direction[0];
        shadow.direction[1] = light_direction[1];
        shadow.direction[2] = light_direction[2];
        
        bool blocked = false;
        
        for (int i = 0; i < num_spheres; i ++)
        {
            double t;
            if (sphere_intersection(shadow, spheres[i], t))
            {
                if (t > 0.001 && t < distance)
                {
                    blocked = true;
                }
            }
        }
        
        for (int i = 0; i < num_triangles; i ++)
        {
            double t, u , v;
            if (triangle_intersection(shadow, triangles[i], t, u , v))
            {
                if (t > 0.001 && t < distance)
                {
                    blocked = true;
                }
            }
            
        }
        
        if (blocked == false)
        {
            visible ++;
        }
        
    }
    return (double) visible / SOFT_SHADOW_SAMPLES;
}


bool in_shadow(const double point[3], const Light& light)
{
    Ray shadow;
    shadow.origin[0] = point[0];
    shadow.origin[1] = point[1];
    shadow.origin[2] = point[2];
    
    subtract(light.position, point, shadow.direction);
    
    double distance = sqrt(dot_product(shadow.direction, shadow.direction));
    
    normalize(shadow.direction);
    
    //intersections between point and the light
    for (int i = 0; i < num_spheres; i ++)
    {
        double t;
        if (sphere_intersection(shadow, spheres[i], t))
        {
            if (t > 0.001 && t < distance)
            {
                return true;
            }
        }
    }
    
    for (int i = 0; i < num_triangles; i ++)
    {
        double t, u , v;
        if (triangle_intersection(shadow, triangles[i], t, u , v))
        {
            if (t > 0.001 && t < distance)
            {
                return true;
            }
        }
    }
    return false;
}

void phong_illumination(const Intersection& intersection, const Ray& ray, double color[3])
{
    color[0] = ambient_light[0] * intersection.color_diffuse[0];
    color[1] = ambient_light[1] * intersection.color_diffuse[1];
    color[2] = ambient_light[2] * intersection.color_diffuse[2];
    
    for (int i = 0; i < num_lights; i ++)
    {
        double soft_shadow_factor = soft_shadows(intersection.point, lights[i]);
        
        if (soft_shadow_factor > 0.0)
        {
            double light_direction[3];
            subtract(lights[i].position, intersection.point, light_direction);
            normalize(light_direction);
            
            //diffuse
            double diffuse = dot_product(intersection.normal, light_direction);
            
            if (diffuse > 0)
            {
                color[0] += soft_shadow_factor * lights[i].color[0] * intersection.color_diffuse[0] * diffuse;
                color[1] += soft_shadow_factor * lights[i].color[1] * intersection.color_diffuse[1] * diffuse;
                color[2] += soft_shadow_factor * lights[i].color[2] * intersection.color_diffuse[2] * diffuse;
                
                //reflection
                double reflection[3];
                for (int j = 0; j < 3; j ++)
                {
                    reflection[j] = 2.0 * diffuse * intersection.normal[j] - light_direction[j];
                    normalize(reflection);
                }
                
                //specular
                double view_direction[3];
                view_direction[0] = -ray.direction[0];
                view_direction[1] = -ray.direction[1];
                view_direction[2] = -ray.direction[2];
                normalize(view_direction);
                double r = dot_product(reflection, view_direction);
                if (r > 0)
                {
                    double specular = pow(r, intersection.shininess);
                    color[0] += lights[i].color[0] * intersection.color_specular[0] * specular;
                    color[1] += lights[i].color[1] * intersection.color_specular[1] * specular;
                    color[2] += lights[i].color[2] * intersection.color_specular[2] * specular;
                    
                }
            }
            
        }
    }
}
void draw_scene()
{
    double aspect_ratio = (double)WIDTH / (double)HEIGHT;
    double fovRad = fov * M_PI / 180.0;
    double halfHeight = tan(fovRad / 2.0);
    double halfWidth = aspect_ratio * halfHeight;
    
    double cameraPos[3] = {0,0,0};
    
  for(unsigned int x=0; x<WIDTH; x++)
  {
    glPointSize(2.0);  
    // Do not worry about this usage of OpenGL. This is here just so that we can draw the pixels to the screen,
    // after their R,G,B colors were determined by the ray tracer.
    glBegin(GL_POINTS);
    for(unsigned int y=0; y<HEIGHT; y++)
    {
        Ray ray;
        ray.origin[0] = cameraPos[0];
        ray.origin[1] = cameraPos[1];
        ray.origin[2] = cameraPos[2];
        
        //mapping to parametric coordinates
        double u = (2.0 * ((x + 0.5) / WIDTH) - 1.0) * halfWidth;
        double v = (1.0 - 2.0 * ((y + 0.5) / HEIGHT)) * halfHeight;
        
        ray.direction[0] = u;
        ray.direction[1] = v;
        ray.direction[2] = -1.0;
        normalize(ray.direction);
        
        Intersection intersection = find_intersection(ray);
        unsigned char r, g, b;
        
        if (intersection.hit == true)
        {
            double color[3];
            phong_illumination(intersection, ray, color);
            r = (unsigned char)(std::min(255.0, color[0] * 255.0));
            g = (unsigned char)(std::min(255.0, color[1] * 255.0));
            b = (unsigned char)(std::min(255.0, color[2] * 255.0));
        }
        else
        {
            r = 0;
            g = 0;
            b = 0;
        }
        
        plot_pixel(x, y, r, g, b);
    }
    glEnd();
    glFlush();
  }
  printf("Ray tracing completed.\n"); 
  fflush(stdout);
}

void plot_pixel_display(int x, int y, unsigned char r, unsigned char g, unsigned char b)
{
  glColor3f(((float)r) / 255.0f, ((float)g) / 255.0f, ((float)b) / 255.0f);
  glVertex2i(x,y);
}

void plot_pixel_jpeg(int x, int y, unsigned char r, unsigned char g, unsigned char b)
{
  buffer[y][x][0] = r;
  buffer[y][x][1] = g;
  buffer[y][x][2] = b;
}

void plot_pixel(int x, int y, unsigned char r, unsigned char g, unsigned char b)
{
  plot_pixel_display(x,y,r,g,b);
  if(mode == MODE_JPEG)
    plot_pixel_jpeg(x,y,r,g,b);
}

void save_jpg()
{
  printf("Saving JPEG file: %s\n", filename);

  ImageIO img(WIDTH, HEIGHT, 3, &buffer[0][0][0]);
  if (img.save(filename, ImageIO::FORMAT_JPEG) != ImageIO::OK)
    printf("Error in saving\n");
  else 
    printf("File saved successfully\n");
}

void parse_check(const char *expected, char *found)
{
  if(strcasecmp(expected,found))
  {
    printf("Expected '%s ' found '%s '\n", expected, found);
    printf("Parsing error; abnormal program abortion.\n");
    exit(0);
  }
}

void parse_doubles(FILE* file, const char *check, double p[3])
{
  char str[100];
  fscanf(file,"%s",str);
  parse_check(check,str);
  fscanf(file,"%lf %lf %lf",&p[0],&p[1],&p[2]);
  printf("%s %lf %lf %lf\n",check,p[0],p[1],p[2]);
}

void parse_rad(FILE *file, double *r)
{
  char str[100];
  fscanf(file,"%s",str);
  parse_check("rad:",str);
  fscanf(file,"%lf",r);
  printf("rad: %f\n",*r);
}

void parse_shi(FILE *file, double *shi)
{
  char s[100];
  fscanf(file,"%s",s);
  parse_check("shi:",s);
  fscanf(file,"%lf",shi);
  printf("shi: %f\n",*shi);
}

int loadScene(char *argv)
{
  FILE * file = fopen(argv,"r");
  if (!file)
  {
    printf("Unable to open input file %s. Program exiting.\n", argv);
    exit(0);
  }

  int number_of_objects;
  char type[50];
  Triangle t;
  Sphere s;
  Light l;
  fscanf(file,"%i", &number_of_objects);

  printf("number of objects: %i\n",number_of_objects);

  parse_doubles(file,"amb:",ambient_light);

  for(int i=0; i<number_of_objects; i++)
  {
    fscanf(file,"%s\n",type);
    printf("%s\n",type);
    if(strcasecmp(type,"triangle")==0)
    {
      printf("found triangle\n");
      for(int j=0;j < 3;j++)
      {
        parse_doubles(file,"pos:",t.v[j].position);
        parse_doubles(file,"nor:",t.v[j].normal);
        parse_doubles(file,"dif:",t.v[j].color_diffuse);
        parse_doubles(file,"spe:",t.v[j].color_specular);
        parse_shi(file,&t.v[j].shininess);
      }

      if(num_triangles == MAX_TRIANGLES)
      {
        printf("too many triangles, you should increase MAX_TRIANGLES!\n");
        exit(0);
      }
      triangles[num_triangles++] = t;
    }
    else if(strcasecmp(type,"sphere")==0)
    {
      printf("found sphere\n");

      parse_doubles(file,"pos:",s.position);
      parse_rad(file,&s.radius);
      parse_doubles(file,"dif:",s.color_diffuse);
      parse_doubles(file,"spe:",s.color_specular);
      parse_shi(file,&s.shininess);

      if(num_spheres == MAX_SPHERES)
      {
        printf("too many spheres, you should increase MAX_SPHERES!\n");
        exit(0);
      }
      spheres[num_spheres++] = s;
    }
    else if(strcasecmp(type,"light")==0)
    {
      printf("found light\n");
      parse_doubles(file,"pos:",l.position);
      parse_doubles(file,"col:",l.color);

      if(num_lights == MAX_LIGHTS)
      {
        printf("too many lights, you should increase MAX_LIGHTS!\n");
        exit(0);
      }
      lights[num_lights++] = l;
    }
    else
    {
      printf("unknown type in scene description:\n%s\n",type);
      exit(0);
    }
  }
  return 0;
}

void display()
{
}

void init()
{
  glMatrixMode(GL_PROJECTION);
  glOrtho(0,WIDTH,0,HEIGHT,1,-1);
  glMatrixMode(GL_MODELVIEW);
  glLoadIdentity();

  glClearColor(0,0,0,0);
  glClear(GL_COLOR_BUFFER_BIT);
}

void idle()
{
  // Hack to make it only draw once.
  static int once=0;
  if(!once)
  {
    draw_scene();
    if(mode == MODE_JPEG)
      save_jpg();
  }
  once=1;
}

int main(int argc, char ** argv)
{
  if ((argc < 2) || (argc > 3))
  {  
    printf ("Usage: %s <input scenefile> [output jpegname]\n", argv[0]);
    exit(0);
  }
  if(argc == 3)
  {
    mode = MODE_JPEG;
    filename = argv[2];
  }
  else if(argc == 2)
    mode = MODE_DISPLAY;

  glutInit(&argc,argv);
  loadScene(argv[1]);

  glutInitDisplayMode(GLUT_RGBA | GLUT_SINGLE);
  glutInitWindowPosition(0,0);
  glutInitWindowSize(WIDTH,HEIGHT);
  int window = glutCreateWindow("Ray Tracer");
  #ifdef __APPLE__
    // This is needed on recent Mac OS X versions to correctly display the window.
    glutReshapeWindow(WIDTH - 1, HEIGHT - 1);
  #endif
  glutDisplayFunc(display);
  glutIdleFunc(idle);
  init();
  glutMainLoop();
}

