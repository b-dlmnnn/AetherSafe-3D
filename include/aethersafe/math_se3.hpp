#pragma once
#include <array>
#include <cmath>
#include <cstddef>

namespace aethersafe {
template <std::size_t R, std::size_t C>
struct Mat {
    std::array<double, R * C> m{};
    static constexpr Mat zero() noexcept { return Mat{}; }
    static constexpr Mat identity() noexcept {
        Mat out{};
        for (std::size_t i = 0; i < R; ++i) out(i, i) = 1.0;
        return out;
    }
    constexpr double& operator()(std::size_t r, std::size_t c) noexcept { return m[r * C + c]; }
    constexpr double operator()(std::size_t r, std::size_t c) const noexcept { return m[r * C + c]; }
    Mat operator+(const Mat& rhs) const noexcept { Mat o{}; for (std::size_t i=0;i<R*C;++i) o.m[i]=m[i]+rhs.m[i]; return o; }
    Mat operator-(const Mat& rhs) const noexcept { Mat o{}; for (std::size_t i=0;i<R*C;++i) o.m[i]=m[i]-rhs.m[i]; return o; }
    Mat operator*(double s) const noexcept { Mat o{}; for (std::size_t i=0;i<R*C;++i) o.m[i]=m[i]*s; return o; }
    template <std::size_t K>
    Mat<R, K> operator*(const Mat<C, K>& rhs) const noexcept {
        Mat<R, K> o{};
        for (std::size_t i=0;i<R;++i) for (std::size_t k=0;k<C;++k) { double a=(*this)(i,k); for (std::size_t j=0;j<K;++j) o(i,j)+=a*rhs(k,j); }
        return o;
    }
    Mat<C, R> transpose() const noexcept { Mat<C, R> o{}; for (std::size_t i=0;i<R;++i) for (std::size_t j=0;j<C;++j) o(j,i)=(*this)(i,j); return o; }
};

struct SE3 {
    Mat<3, 3> R = Mat<3, 3>::identity();
    Mat<3, 1> t = Mat<3, 1>::zero();
    static SE3 fromTwist(const Mat<3, 1>& v, const Mat<3, 1>& w, double dt) noexcept {
        SE3 out; Mat<3, 1> th_v = w * dt;
        const double th2 = th_v(0,0)*th_v(0,0) + th_v(1,0)*th_v(1,0) + th_v(2,0)*th_v(2,0);
        const double th = std::sqrt(th2);
        Mat<3, 3> W = Mat<3, 3>::zero();
        W(0,1)=-th_v(2,0); W(0,2)=th_v(1,0); W(1,0)=th_v(2,0); W(1,2)=-th_v(0,0); W(2,0)=-th_v(1,0); W(2,1)=th_v(0,0);
        double A = (th < 1e-6) ? (1.0 - th2/6.0) : (std::sin(th)/th);
        double B = (th < 1e-6) ? (0.5 - th2/24.0) : ((1.0 - std::cos(th))/th2);
        out.R = Mat<3, 3>::identity() + (W * A) + ((W * W) * B);
        out.t = v * dt;
        return out;
    }
    SE3 inverse() const noexcept { SE3 inv; inv.R = R.transpose(); inv.t = (inv.R * t) * (-1.0); return inv; }
};

inline bool invert3x3(const Mat<3, 3>& A, Mat<3, 3>& inv) noexcept {
    const double a=A(0,0),b=A(0,1),c=A(0,2), d=A(1,0),e=A(1,1),f=A(1,2), g=A(2,0),h=A(2,1),i=A(2,2);
    const double c00=e*i-f*h, c01=-(d*i-f*g), c02=d*h-e*g;
    const double c10=-(b*i-c*h), c11=a*i-c*g, c12=-(a*h-b*g);
    const double c20=b*f-c*e, c21=-(a*f-c*d), c22=a*e-b*d;
    const double det = a*c00 + b*c01 + c*c02;
    if (std::fabs(det) < 1e-12) return false;
    const double s = 1.0 / det;
    inv(0,0)=c00*s; inv(0,1)=c10*s; inv(0,2)=c20*s;
    inv(1,0)=c01*s; inv(1,1)=c11*s; inv(1,2)=c21*s;
    inv(2,0)=c02*s; inv(2,1)=c12*s; inv(2,2)=c22*s;
    return true;
}
}
